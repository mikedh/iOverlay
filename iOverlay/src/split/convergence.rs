//! Convergence policy for the iterative split solver — a self-contained,
//! geometry-free state machine so it can be reasoned about and tested in
//! isolation, and so the solver files (`solver_tree`/`solver_fragment`/
//! `solver_list`) only need a few call-site lines.
//!
//! ## The problem
//!
//! The split solvers run a `while need_to_fix` loop: detect crossings, then
//! `apply` (split segments at the crossings) and re-check. On near-coincident
//! input, integer snap-rounding turns crossings into *new* near-coincident
//! crossings, so a naive loop can multiply the segment count every pass (the
//! "isogrid"/"ring" cascade) — unbounded time and memory.
//!
//! ## Three regimes, distinguished by their APPLY trajectory
//!
//! The hard part is that `round_count` (how many crossings were snap-rounded)
//! alone cannot classify an input *before* committing a split — its magnitude is
//! ordered the wrong way:
//!
//! | regime | example | `round_count / segs` | what one `apply` does |
//! |---|---|---|---|
//! | **converging** | dense projection slice of thin real triangles | 3.2 (HIGH) | resolves it (round → 0) |
//! | **diverging**  | isogrid snap cascade | 0.37 (LOW) | grows segments ~1.7× |
//! | **stalled**    | ring_DFM1 fractional interior crossings | high | grows / round stays high |
//!
//! The converging slice has a *higher* `round_count` ratio than the diverging
//! cascade, so escalating on `round_count*3 > segments` collapses the slice
//! (→ degenerate slivers / speckles) while *under*-reacting to a grown cascade.
//! The reliable signal is the **post-`apply` trajectory**, so the policy is
//! **apply-first**: commit at least one split, then escalate only on observed
//! non-convergence —
//!
//! - **diverging** is caught by *multiplicative growth*: an `apply` that grows
//!   the segment count ≥1.5× (only marks can grow segments, so this is a true
//!   cascade) → escalate.
//! - **stalled** is caught by the *round gate*: `round_count*3 > segments` after
//!   we have already applied at least once → the radius is not resolving it →
//!   escalate; if escalation keeps failing, jump straight to the collapse radius.
//! - **converging** trips neither (grows <1.5×, `round_count` falls below the
//!   gate as it resolves) → it just commits and finishes, never escalated.
//!
//! Escalating an already-converged input is harmless: the next detection finds
//! no marks and the loop returns the committed result, so the growth signal can
//! never over-collapse a finished union.
//!
//! ## Why this is bounded for ANY input
//!
//! Commits only happen while neither signal fires, i.e. growth is sub-1.5× and
//! `round_count` is below the gate — a decaying regime. The cumulative growth cap
//! ([`MAX_GROWTH_FACTOR`]) and the hard [`MAX_PASSES`] cap make the
//! `O(n₀)`-memory / bounded-passes guarantee explicit and independent of the
//! input (proven on the state machine by the `proptest` below). The output for
//! inputs that only converge at the collapse radius is whatever integer
//! snap-rounding yields there — bounded and valid, not minimal-radius-optimal
//! (iOverlay is a snap-rounding boolean, not an exact-predicate one).

use crate::split::snap_radius::SnapRadius;

/// Only inputs this large are escalated; smaller ones are `O(n²)`-cheap and
/// always committed. Gating here also keeps the radius from escalating on tiny /
/// narrow-int inputs where a large radius would overflow the coordinate type.
const GUARD_MIN_SEGMENTS: usize = 1024;

/// Consecutive *stalled* escalations (radius doubled, `round_count` still not
/// dropping) before jumping straight to the collapse radius. Small so the
/// radius-insensitive "ring" case resolves fast; ≥2 so a union that merely needs
/// a slightly coarser radius gets a chance to converge there before collapsing.
const MAX_ESCAL_STALL: usize = 2;

/// Cumulative growth cap: if `apply` ever grows the segment count past
/// `n₀ · MAX_GROWTH_FACTOR`, force the collapse radius. A *cumulative* bound (not
/// a per-pass ratio, which integer-truncated growth just under the ratio can
/// evade) so it bounds peak memory to a fixed multiple of the input for ANY
/// growth trajectory. Generous: realistic unions grow only a few ×, so it never
/// fires on legitimate geometry — the explicit `O(n₀)` guarantee, while the
/// growth/round signals do the real work.
const MAX_GROWTH_FACTOR: usize = 64;

/// Absolute ceiling on loop passes — a backstop independent of the radius ramp
/// and the guards. Far above any legitimate convergence (HIGH precision needs
/// ≤ ~60), so it only ever fires on pathological input.
const MAX_PASSES: usize = 128;

/// Per-pass cap on accumulated intersection marks before `fragment_split` should
/// abandon the grid solver and fall back to the (bounded) tree solver.
///
/// Dense *collinear overlap* makes `bin_split` O(K²) in marks while `round_count`
/// stays 0 (overlap crossings are `CrossType::Overlay` → `is_round=false`), so
/// the convergence policy above is structurally blind to it and `apply`'s
/// `reserve(marks.len())` would explode. Capping the marks accumulation bounds
/// memory for ANY input; the fallback to `tree_split` (whose expiring sweep
/// handles dense overlap in O(n log n)) keeps the result correct. Generous
/// (×64, with a floor) so legitimate sparse-crossing fragment inputs never hit
/// it — and since the fallback is *always correct*, over-triggering only ever
/// costs using the tree solver instead of the grid (perf, never correctness).
pub(super) fn marks_cap(segments: usize) -> usize {
    const FACTOR: usize = 64;
    const FLOOR: usize = 1 << 14;
    segments.saturating_mul(FACTOR).max(FLOOR)
}

/// What the solver should do after a cross-detection pass.
pub(super) enum GuardAction {
    /// Escalate the snap radius and redo the pass WITHOUT committing the split.
    Escalate,
    /// Commit the split (`apply`) at the current radius.
    Apply,
}

/// Per-solve convergence state machine. Construct once per split solve; call
/// [`ConvergenceGuard::decide`] after each cross-detection pass and
/// [`ConvergenceGuard::note_applied`] after each committed `apply`.
pub(super) struct ConvergenceGuard {
    /// Segment count at solve start, for the cumulative growth cap.
    initial_len: usize,
    /// Segment count after the previous `apply`, to measure per-apply growth.
    prev_len: usize,
    /// `round_count` at the previous escalation, to detect a radius doubling that
    /// stopped reducing rounding (→ jump to the collapse radius).
    prev_round: usize,
    /// The last committed `apply` grew the segment count ≥1.5× (a cascade signal).
    grew_fast: bool,
    /// At least one split has been committed this solve (enables escalation —
    /// "apply-first": a converging input gets to commit before we ever escalate).
    has_applied: bool,
    /// Consecutive stalled escalations — jump to the collapse radius at
    /// [`MAX_ESCAL_STALL`].
    escal_stall: usize,
    /// Loop passes so far (for [`MAX_PASSES`]).
    pass: usize,
    #[cfg(test)]
    max_segments: usize,
    /// Test-only: disable the cumulative growth cap to reproduce the unbounded
    /// behavior it guarantees against.
    #[cfg(test)]
    disable_growth_backstop: bool,
}

impl ConvergenceGuard {
    pub(super) fn new(initial_len: usize) -> Self {
        Self {
            initial_len,
            prev_len: initial_len,
            prev_round: usize::MAX,
            grew_fast: false,
            has_applied: false,
            escal_stall: 0,
            pass: 0,
            #[cfg(test)]
            max_segments: initial_len,
            #[cfg(test)]
            disable_growth_backstop: false,
        }
    }

    /// Decide whether to commit the split or escalate-and-redo, given this pass's
    /// `round_count` and current `segments` count. Mutates `snap_radius`
    /// (increment / jump-to-collapse) as needed.
    pub(super) fn decide(
        &mut self,
        round_count: usize,
        segments: usize,
        snap_radius: &mut SnapRadius,
    ) -> GuardAction {
        self.pass += 1;
        #[cfg(test)]
        {
            self.max_segments = self.max_segments.max(segments);
        }

        // Hard pass cap (defensive): once exceeded, stop escalating — commit at
        // the collapse radius.
        if self.pass > MAX_PASSES {
            snap_radius.set_maxed();
        }

        // Apply-first: small inputs are O(n²)-cheap and a maxed radius must commit
        // (the collapse radius always converges), so commit unconditionally.
        if snap_radius.is_maxed() || segments <= GUARD_MIN_SEGMENTS {
            return GuardAction::Apply;
        }

        // Non-convergence signals (observed from the trajectory):
        //   - diverging: the previous apply grew the segments ≥1.5× (cascade);
        //   - stalled:   round_count is still high vs the segment count.
        let not_converging = self.grew_fast || round_count.saturating_mul(3) > segments;

        // Escalate only AFTER at least one committed apply (apply-first), so a
        // converging input — even one with a high first-pass round_count — gets to
        // commit and finish instead of being collapsed.
        if not_converging && self.has_applied {
            self.escal_stall += 1;
            if round_count < self.prev_round && self.escal_stall < MAX_ESCAL_STALL {
                self.prev_round = round_count;
                snap_radius.increment();
            } else {
                snap_radius.set_maxed();
            }
            return GuardAction::Escalate;
        }

        GuardAction::Apply
    }

    /// Record the post-`apply` segment count: measure per-apply growth (the
    /// cascade signal) and enforce the cumulative growth cap (the explicit
    /// `O(n₀)`-memory guarantee that no growth trajectory can evade).
    pub(super) fn note_applied(&mut self, segments: usize, snap_radius: &mut SnapRadius) {
        #[cfg(test)]
        {
            self.max_segments = self.max_segments.max(segments);
        }

        // ≥1.5× growth this apply (`segments * 2 >= prev_len * 3`).
        self.grew_fast = segments.saturating_mul(2) >= self.prev_len.saturating_mul(3);
        self.prev_len = segments;
        self.has_applied = true;

        if self.backstop_enabled()
            && segments >= self.initial_len.saturating_mul(MAX_GROWTH_FACTOR)
            && !snap_radius.is_maxed()
        {
            snap_radius.set_maxed();
        }
    }

    #[cfg(test)]
    fn backstop_enabled(&self) -> bool {
        !self.disable_growth_backstop
    }
    #[cfg(not(test))]
    #[inline(always)]
    fn backstop_enabled(&self) -> bool {
        true
    }

    #[cfg(test)]
    fn with_growth_backstop_disabled(initial_len: usize) -> Self {
        Self {
            disable_growth_backstop: true,
            ..Self::new(initial_len)
        }
    }
    #[cfg(test)]
    fn max_segments(&self) -> usize {
        self.max_segments
    }
    #[cfg(test)]
    fn pass_count(&self) -> usize {
        self.pass
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::solver::{Precision, Solver};
    use proptest::prelude::*;

    fn high_radius() -> SnapRadius {
        Solver::with_precision(Precision::HIGH).snap_radius()
    }

    /// Model one split solve as a pure (round_count, growth) sequence and run the
    /// guard to a fixpoint. `round_of(pass, segs) -> round` is this pass's
    /// detected round_count; `apply_growth(segs) -> new_segs` is what a committed
    /// apply does. Escalation neither commits nor grows. A maxed radius collapses
    /// → the next apply converges. An apply that reports the SAME segment count
    /// (no growth) is treated as a converged fixpoint. Returns (passes, peak, ok).
    fn drive(
        mut guard: ConvergenceGuard,
        n0: usize,
        round_of: impl Fn(usize, usize) -> usize,
        apply_growth: impl Fn(usize) -> usize,
    ) -> (usize, usize, bool) {
        let mut sr = high_radius();
        let mut segs = n0;
        let mut converged = false;
        // Generous hard stop so a buggy *test model* can't loop forever; the
        // guard's own MAX_PASSES should always trip well before this.
        for model_pass in 0..1_000_000usize {
            let round = round_of(model_pass, segs);
            match guard.decide(round, segs, &mut sr) {
                GuardAction::Escalate => {
                    // No commit, no growth. A converged input (round → 0) re-detects
                    // empty and the real solver returns; model that here.
                    if round == 0 {
                        converged = true;
                        break;
                    }
                }
                GuardAction::Apply => {
                    let next = if sr.is_maxed() {
                        converged = true; // collapse radius resolves the split
                        segs
                    } else {
                        apply_growth(segs)
                    };
                    if next == segs {
                        converged = true;
                    }
                    segs = next;
                    guard.note_applied(segs, &mut sr);
                    if converged {
                        break;
                    }
                }
            }
        }
        (guard.pass_count(), guard.max_segments(), converged)
    }

    // ── Named regime cases ─────────────────────────────────────────────────

    #[test]
    fn clean_input_commits_immediately_without_escalating() {
        // round_count = 0 (nothing to snap), no growth: the first apply converges.
        let guard = ConvergenceGuard::new(5000);
        let (passes, peak, converged) = drive(guard, 5000, |_, _| 0, |s| s);
        assert!(converged);
        assert_eq!(passes, 1);
        assert_eq!(peak, 5000);
    }

    #[test]
    fn dense_converging_union_commits_and_is_never_escalated() {
        // The `test_project_no_speckles` regression in miniature: a dense union
        // with a HIGH first-pass round_count (3.2× segments) that resolves in ONE
        // apply (round_count → 0), growing only ~1.1×. Apply-first must commit it
        // and never escalate/collapse it (escalation here → over-merge → speckles).
        let n0 = 2896;
        let guard = ConvergenceGuard::new(n0);
        let round_of = |pass: usize, _segs: usize| if pass == 0 { 9136 } else { 0 };
        let grow = |s: usize| if s == 2896 { 3200 } else { s }; // 1.1×, then done
        let (passes, peak, converged) = drive(guard, n0, round_of, grow);
        assert!(converged);
        assert!(passes <= 2, "should converge in ~1 apply, got {passes}");
        assert_eq!(peak, 3200, "must commit the real split, not collapse it");
    }

    #[test]
    fn ring_flat_round_count_jumps_to_collapse_fast() {
        // round_count high and FLAT (radius-insensitive), like ring_DFM1.
        // Apply-first commits ONE pass; then the round gate fires and — round_count
        // not dropping across escalations — jumps to collapse. Bounded, fast.
        let n0 = 20_000;
        let guard = ConvergenceGuard::new(n0);
        let round_of = |_pass: usize, s: usize| s; // round == segs: way over the gate
        let grow = |s: usize| s + s / 10; // 1.1× (stall, not a growth cascade)
        let (passes, peak, converged) = drive(guard, n0, round_of, grow);
        assert!(converged);
        assert!(passes <= 5, "ring-flat should jump fast, got {passes} passes");
        assert!(peak <= n0 * 2, "stall must not grow much: peak {peak}");
    }

    #[test]
    fn diverging_cascade_caught_by_growth_signal() {
        // isogrid-like: round_count is LOW relative to segments (below the gate),
        // so only the multiplicative-growth signal catches it. Apply-first commits
        // once (one 1.7× growth), then `grew_fast` escalates → jump. Bounded.
        let n0 = 6643;
        let guard = ConvergenceGuard::new(n0);
        let round_of = |_pass: usize, s: usize| s / 4; // ratio 0.25 — below the round gate
        let grow = |s: usize| (s * 17) / 10; // 1.7× ≥ 1.5× → grew_fast
        let (passes, peak, converged) = drive(guard, n0, round_of, grow);
        assert!(converged);
        assert!(passes <= 6, "should jump within a couple escalations, got {passes}");
        assert!(peak <= n0 * 2, "one growth then jump; peak {peak}");
    }

    #[test]
    fn slow_subcascade_bounded_by_cumulative_cap() {
        // Adversarial: growth 1.4× (just under the grew_fast threshold) with a
        // below-gate round_count, so NEITHER the growth signal NOR the round gate
        // fires and every pass commits. Only the cumulative cap bounds it.
        let n0 = 4096;
        let guard = ConvergenceGuard::new(n0);
        let round_of = |_pass: usize, s: usize| s / 4; // below the gate
        let grow = |s: usize| (s * 7) / 5; // 1.4× < 1.5×
        let (passes, peak, converged) = drive(guard, n0, round_of, grow);
        assert!(converged, "cumulative cap must force convergence");
        let bound = n0 * MAX_GROWTH_FACTOR * 2; // cap fires at n0·64; peak ≤ 1.4× past it
        assert!(peak <= bound, "peak {peak} exceeded bound {bound}");
        assert!(passes <= MAX_PASSES);
    }

    #[test]
    fn slow_subcascade_is_unbounded_without_the_cap() {
        // REPRODUCE THE HANG: identical 1.4×-growth / below-gate model with the
        // cumulative cap DISABLED. Every pass commits (neither signal fires), so
        // only MAX_PASSES stops it — by which point segments have exploded far
        // past any O(n₀) bound. This is exactly the gap the cap closes.
        let n0 = 4096;
        let guard = ConvergenceGuard::with_growth_backstop_disabled(n0);
        let round_of = |_pass: usize, s: usize| s / 4;
        let grow = |s: usize| s.saturating_mul(7) / 5; // 1.4×, saturating
        let (_passes, peak, _converged) = drive(guard, n0, round_of, grow);
        assert!(
            peak > n0.saturating_mul(1_000_000),
            "without the cap the cascade must explode; peak was only {peak} (n0={n0})"
        );
    }

    #[test]
    fn marks_cap_scales_and_floors() {
        // Scales ×64 above the floor; floored for small inputs. Monotonic.
        assert_eq!(marks_cap(1 << 20), (1 << 20) * 64);
        assert!(marks_cap(10) >= 1 << 14, "small inputs get the floor");
        assert!(marks_cap(100_000) > marks_cap(1_000));
        assert_eq!(marks_cap(usize::MAX), usize::MAX, "saturates, never overflows");
    }

    // ── Pure-policy proptest: the bound holds for ANY sequence ──────────────

    proptest! {
        /// For an arbitrary per-pass round_count sequence and an apply-growth
        /// model, the guard ALWAYS terminates within the pass bound, reaches a
        /// converged/collapsed state, and keeps the peak segment count within a
        /// fixed multiple of n0 — independent of the sequence.
        #[test]
        fn guard_bounds_any_sequence(
            n0 in 1usize..100_000,
            round_num in prop::collection::vec(0usize..8, 1..40),
            // per-pass growth numerator over 10 (10 = no growth … 30 = 3×).
            grow_num in prop::collection::vec(10usize..30, 1..40),
        ) {
            let rseq = round_num.clone();
            let round_of = move |pass: usize, s: usize| {
                let k = rseq[pass % rseq.len()];
                (s / 4).saturating_mul(k)
            };
            let gseq = grow_num.clone();
            let grow = move |s: usize| {
                // growth varies per pass; counter to make it pass-dependent via segs.
                let g = gseq[(s ^ (s >> 7)) % gseq.len()];
                s.saturating_mul(g) / 10
            };
            let guard = ConvergenceGuard::new(n0);
            let (passes, peak, converged) = drive(guard, n0, round_of, grow);

            prop_assert!(passes <= MAX_PASSES + 4, "passes {passes} exceeded bound");
            prop_assert!(converged, "guard failed to reach convergence");
            // Peak is a fixed multiple of n0, independent of the sequence.
            let bound = n0.saturating_mul(1 << 12);
            prop_assert!(peak <= bound, "peak {peak} exceeded O(n0) bound {bound} (n0={n0})");
        }

        /// Once the radius is maxed, the guard never escalates again (it must
        /// commit), for any round_count — so the loop always makes progress to
        /// termination.
        #[test]
        fn never_escalates_once_maxed(round in 0usize..10_000_000, segs in 1usize..1_000_000) {
            let mut guard = ConvergenceGuard::new(segs);
            let mut sr = high_radius();
            sr.set_maxed();
            prop_assert!(matches!(guard.decide(round, segs, &mut sr), GuardAction::Apply));
        }

        /// A converging input — first apply grows little (<1.5×) and round_count
        /// then stays below the gate — is NEVER escalated, for any size/start.
        /// This is the `test_project_no_speckles` invariant at the policy layer.
        #[test]
        fn converging_input_never_escalates(
            n0 in 1usize..200_000,
            start_round in 1usize..50_000_000,
        ) {
            let mut guard = ConvergenceGuard::new(n0.max(2048));
            let mut sr = high_radius();
            let n = n0.max(2048);
            // pass 0: high round, apply-first commits (grow 1.1×, < grew_fast).
            prop_assert!(matches!(guard.decide(start_round, n, &mut sr), GuardAction::Apply));
            let n1 = n + n / 10;
            guard.note_applied(n1, &mut sr);
            // subsequent passes: round below the gate, growth decays → always Apply.
            let mut round = (n1 / 4).min(start_round);
            let mut segs = n1;
            for _ in 0..64 {
                let action = guard.decide(round, segs, &mut sr);
                prop_assert!(matches!(action, GuardAction::Apply), "escalated a converging input");
                if round == 0 { break; }
                round /= 2;
                let next = segs + segs / 100; // <1.5×, decaying
                guard.note_applied(next, &mut sr);
                segs = next;
            }
        }
    }
}
