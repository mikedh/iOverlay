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
//! ## The policy: catch a cascade BEFORE it commits, but only on large inputs
//!
//! Each pass reports `round_count` — how many crossings had to be snap-rounded.
//! When that is pervasive (`round_count * 3 > segments`) the radius is too fine:
//! committing the split would snap-round into a fresh thicket of crossings and
//! the segment count explodes. So we **escalate** — raise the snap radius and
//! redo the pass *without committing* — and if a radius doubling stops reducing
//! `round_count` (the radius-insensitive "ring" case) we jump straight to the
//! collapse radius. Escalating *before* the commit is what bounds memory: a real
//! cascade (e.g. a ring union of ~20k segments that would balloon to ~130k in one
//! apply) never grows, because the explosive apply is never performed.
//!
//! Crucially this fires **only on large inputs** ([`GUARD_MIN_SEGMENTS`], set to
//! the `list`→`tree` solver boundary). Below it, two things are true: the union
//! is `O(n²)`-cheap and, if it *does* cascade, it grows past the boundary and
//! `list_split` hands it to `tree_split` (which is guarded) — AND, decisively, a
//! small *dense but converging* union (e.g. a projection cross-section of thin
//! real triangles: high `round_count`, yet it resolves in one apply) MUST be
//! committed at the fine radius. Escalating such a union snaps its slivers
//! together into degenerate, near-zero-area rings (the `test_project_no_speckles`
//! regression). `round_count` magnitude cannot tell that converging slice from a
//! cascade (the slice's ratio is actually *higher*), so the size gate, not the
//! ratio, is what protects it: small unions are never escalated, they just commit
//! and converge.
//!
//! ## Why this is bounded for ANY input
//!
//! `snap_radius` increases every escalation and saturates at the collapse radius
//! (`is_maxed`), after which the guard always commits — so passes are bounded.
//! The pre-apply escalation caps per-apply growth on large inputs; the cumulative
//! growth cap ([`MAX_GROWTH_FACTOR`]) bounds any cascade that slips below the
//! ratio gate while still growing; and [`MAX_PASSES`] is a hard ceiling. Together
//! they give `O(n₀)` peak memory and bounded passes for ANY input — proven on the
//! state machine by the `proptest` below. The output for inputs that only
//! converge at the collapse radius is whatever integer snap-rounding yields there
//! — bounded and valid, not minimal-radius-optimal (iOverlay is a snap-rounding
//! boolean, not an exact-predicate one).

use crate::split::snap_radius::SnapRadius;

/// Inputs at least this large are subject to the pre-apply cascade gate; smaller
/// ones are always committed (they are `O(n²)`-cheap, `list_split` escalates them
/// to the guarded `tree_split` if they grow, and a small dense *converging* union
/// must commit at the fine radius rather than be collapsed). Kept equal to the
/// `list`→`tree` routing boundary (`Solver::MAX_SPLIT_LIST_COUNT`, 4000), so the
/// gate's scope matches which solver actually handles cascade-prone sizes.
const GUARD_MIN_SEGMENTS: usize = 4_000;

/// Cumulative growth cap: if `apply` ever grows the segment count past
/// `n₀ · MAX_GROWTH_FACTOR`, force the collapse radius. A *cumulative* bound (not
/// a per-pass ratio, which integer-truncated growth just under the ratio can
/// evade) so it bounds peak memory to a fixed multiple of the input for ANY
/// growth trajectory — covering a cascade whose `round_count` stays just below
/// the ratio gate while it grows. Generous: realistic unions grow only a few ×.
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
    /// `round_count` at the previous escalation, to detect a radius doubling that
    /// stopped reducing rounding (→ jump straight to the collapse radius).
    prev_round: usize,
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
            prev_round: usize::MAX,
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

        // Cascade gate (large inputs only): pervasive snap-rounding means the
        // radius is too fine — escalate WITHOUT committing the explosive apply.
        // If a doubling stopped reducing round_count, jump to the collapse radius.
        // Small inputs (< GUARD_MIN_SEGMENTS) are never escalated: they commit and
        // converge at the fine radius (escalating a small dense-but-converging
        // union would over-merge it into speckles), and a small union that truly
        // cascades grows past the boundary into the guarded tree_split.
        if segments > GUARD_MIN_SEGMENTS
            && round_count.saturating_mul(3) > segments
            && !snap_radius.is_maxed()
        {
            if round_count < self.prev_round {
                self.prev_round = round_count;
                snap_radius.increment();
            } else {
                snap_radius.set_maxed();
            }
            return GuardAction::Escalate;
        }

        GuardAction::Apply
    }

    /// Record the post-`apply` segment count and enforce the cumulative growth
    /// cap — the explicit `O(n₀)`-memory guarantee that no growth trajectory can
    /// evade (it backs up the pre-apply gate for a cascade whose `round_count`
    /// stays just below the ratio while the segment count still climbs).
    pub(super) fn note_applied(&mut self, segments: usize, snap_radius: &mut SnapRadius) {
        #[cfg(test)]
        {
            self.max_segments = self.max_segments.max(segments);
        }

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
    /// guard to a fixpoint. `round_of(pass, segs) -> round` is this pass's detected
    /// round_count; `apply_growth(segs) -> new_segs` is what a committed apply
    /// does. Escalation neither commits nor grows. A maxed radius collapses → the
    /// next apply converges; an apply that does not change the count converges.
    /// Returns (passes, peak_segments, converged).
    fn drive(
        mut guard: ConvergenceGuard,
        n0: usize,
        round_of: impl Fn(usize, usize) -> usize,
        apply_growth: impl Fn(usize) -> usize,
    ) -> (usize, usize, bool) {
        let mut sr = high_radius();
        let mut segs = n0;
        let mut converged = false;
        for model_pass in 0..1_000_000usize {
            let round = round_of(model_pass, segs);
            match guard.decide(round, segs, &mut sr) {
                GuardAction::Escalate => { /* no commit, no growth */ }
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
    fn clean_input_commits_immediately() {
        // round_count = 0 (nothing to snap), no growth: the first apply converges.
        let guard = ConvergenceGuard::new(5000);
        let (passes, peak, converged) = drive(guard, 5000, |_, _| 0, |s| s);
        assert!(converged);
        assert_eq!(passes, 1);
        assert_eq!(peak, 5000);
    }

    #[test]
    fn small_dense_converging_union_is_never_escalated() {
        // The `test_project_no_speckles` regression in miniature: a SMALL union
        // (< GUARD_MIN_SEGMENTS) with a HIGH first-pass round_count (3.2× segments)
        // that resolves in one apply. The size gate must keep it from ever being
        // escalated/collapsed (escalation here → over-merged slivers → speckles).
        let n0 = 2896; // < 4000 → list_split → never gated
        let mut guard = ConvergenceGuard::new(n0);
        let mut sr = high_radius();
        // Even with a pathologically high round_count, a sub-threshold union
        // always commits.
        assert!(matches!(guard.decide(9136, n0, &mut sr), GuardAction::Apply));
        assert!(matches!(guard.decide(9136, n0, &mut sr), GuardAction::Apply));
        assert!(!sr.is_maxed(), "a small union must not be collapsed");
    }

    #[test]
    fn large_cascade_escalates_before_growing_and_jumps() {
        // ring/isogrid: a LARGE input with pervasive, radius-insensitive rounding.
        // The gate escalates BEFORE any apply (so the segment count never grows),
        // and — round_count flat across the doubling — jumps to collapse. Peak ==
        // n0: the explosive apply is never performed.
        let n0 = 20_000;
        let guard = ConvergenceGuard::new(n0);
        let round_of = |_pass: usize, s: usize| s; // round == segs: way over the gate, flat
        let grow = |s: usize| s.saturating_mul(10); // would explode IF ever applied pre-collapse
        let (passes, peak, converged) = drive(guard, n0, round_of, grow);
        assert!(converged);
        assert!(passes <= 4, "should jump fast, got {passes} passes");
        assert_eq!(peak, n0, "escalation must happen BEFORE any growth");
    }

    #[test]
    fn subgate_cascade_bounded_by_cumulative_cap() {
        // A large cascade whose round_count stays just BELOW the ratio gate
        // (round*3 <= segs) so the gate never fires, yet it grows 1.4× per apply.
        // Only the cumulative cap bounds it.
        let n0 = 8000;
        let guard = ConvergenceGuard::new(n0);
        let round_of = |_pass: usize, s: usize| s / 4; // 0.75·segs < segs → below the gate
        let grow = |s: usize| (s * 7) / 5; // 1.4×
        let (passes, peak, converged) = drive(guard, n0, round_of, grow);
        assert!(converged, "cumulative cap must force convergence");
        let bound = n0 * MAX_GROWTH_FACTOR * 2;
        assert!(peak <= bound, "peak {peak} exceeded bound {bound}");
        assert!(passes <= MAX_PASSES);
    }

    #[test]
    fn subgate_cascade_is_unbounded_without_the_cap() {
        // REPRODUCE THE HANG: identical below-gate 1.4×-growth cascade with the
        // cumulative cap DISABLED. The gate never fires (round below ratio) and
        // every pass commits, so only MAX_PASSES stops it — by which point the
        // segment count has exploded far past any O(n₀) bound.
        let n0 = 8000;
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
            grow_num in prop::collection::vec(10usize..30, 1..40),
        ) {
            let rseq = round_num.clone();
            let round_of = move |pass: usize, s: usize| {
                let k = rseq[pass % rseq.len()];
                (s / 4).saturating_mul(k)
            };
            let gseq = grow_num.clone();
            let grow = move |s: usize| {
                let g = gseq[(s ^ (s >> 7)) % gseq.len()];
                s.saturating_mul(g) / 10
            };
            let guard = ConvergenceGuard::new(n0);
            let (passes, peak, converged) = drive(guard, n0, round_of, grow);

            prop_assert!(passes <= MAX_PASSES + 4, "passes {passes} exceeded bound");
            prop_assert!(converged, "guard failed to reach convergence");
            let bound = n0.saturating_mul(1 << 12);
            prop_assert!(peak <= bound, "peak {peak} exceeded O(n0) bound {bound} (n0={n0})");
        }

        /// Once the radius is maxed, the guard never escalates again (it must
        /// commit), for any round_count — so the loop always makes progress.
        #[test]
        fn never_escalates_once_maxed(round in 0usize..10_000_000, segs in 1usize..1_000_000) {
            let mut guard = ConvergenceGuard::new(segs);
            let mut sr = high_radius();
            sr.set_maxed();
            prop_assert!(matches!(guard.decide(round, segs, &mut sr), GuardAction::Apply));
        }

        /// A small input (< GUARD_MIN_SEGMENTS) is NEVER escalated, for any
        /// round_count — it always commits. This is the `test_project_no_speckles`
        /// invariant (small dense converging slices) at the policy layer.
        #[test]
        fn small_input_never_escalates(
            segs in 1usize..GUARD_MIN_SEGMENTS,
            round in 0usize..50_000_000,
        ) {
            let mut guard = ConvergenceGuard::new(segs);
            let mut sr = high_radius();
            for _ in 0..8 {
                prop_assert!(matches!(guard.decide(round, segs, &mut sr), GuardAction::Apply));
                prop_assert!(!sr.is_maxed(), "a small union must never be collapsed");
            }
        }
    }
}
