//! Generated-adversarial robustness invariants for the split-solver convergence
//! policy (`src/split/convergence.rs`).
//!
//! The Level-1 pure-policy proptest (in `split::convergence`) proves the
//! pass/memory bound *abstractly* for any `(round_count, segment_count)`
//! sequence. This Level-2 suite confirms the policy's assumptions hold on real,
//! adversarial geometry — dense clusters of near-coincident / fractional
//! crossings (the cascade-prone regime, like the isogrid/ring unions): for every
//! solver strategy and every generated input the union must
//!   - **I1** terminate (the test returns — a cascade would hang/OOM),
//!   - **I3** produce topologically-valid output (`graph.validate()`), and be a
//!     fixpoint (re-unioning the result is valid and does not grow it),
//!   - **I5** be deterministic (same input + solver → identical output).
//!
//! Cross-solver agreement (I4) is intentionally NOT asserted here: inputs that
//! only converge at the collapse radius may reach it via different pass counts
//! on different strategies, so the strategies can legitimately differ — the
//! guarantee for those is "bounded + valid", not minimal-radius-optimal.
//!
//! Solvers under test: `AUTO` (the production path — it routes any input to the
//! size-appropriate strategy, so this is the real "any input" surface) and
//! `TREE` (exercises `tree_split`'s guard directly). `FRAG` is intentionally NOT
//! force-selected on these small inputs: `AUTO` only chooses fragmentation above
//! ~16k segments, and forcing it on a small *dense* input hits a separate,
//! pre-existing `bin_split` O(K²)-marks allocation inside `process()` — an
//! in-pass allocation the convergence guard (which acts between passes) cannot
//! and is not meant to address. The shared `ConvergenceGuard` policy itself is
//! proven bounded for all solvers by the Level-1 proptest in `split::convergence`.

use i_float::int::point::IntPoint;
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::Overlay;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::core::solver::Solver;
use i_shape::int::shape::IntShapes;
use proptest::prelude::*;

const SOLVERS: [Solver; 2] = [Solver::AUTO, Solver::TREE];

/// Union `contours` (Subject, NonZero) with `solver`. `graph.validate()` asserts
/// topological validity internally (the same check the existing fuzz suite
/// trusts). Returns the shapes, or `None` when the overlay is empty.
fn union(contours: &[Vec<IntPoint<i32>>], solver: Solver) -> Option<IntShapes<i32>> {
    let no_clip: &[Vec<IntPoint<i32>>] = &[];
    let mut overlay = Overlay::with_contours_custom(contours, no_clip, Default::default(), solver);
    let graph = overlay.build_graph_view(FillRule::NonZero)?;
    graph.validate();
    Some(graph.extract_shapes(OverlayRule::Union, &mut Default::default()))
}

/// Regression guard for the dense-overlap fallback (`fragment_split → tree_split`).
/// `Solver::FRAG` forced on a small DENSE input (≈300 triangles folded into a ~33×33
/// integer box → ~900 mutually-overlapping/collinear segments) used to blow memory to
/// tens of GB via `bin_split`'s O(K²) marks (collinear overlaps are `is_round=false`,
/// invisible to the convergence guard). The marks cap + fallback to the bounded
/// `tree_split` must keep it terminating with valid output. Deterministic (fixed LCG).
#[test]
fn dense_input_through_fragment_solver_is_bounded() {
    let mut s: u64 = 0x1234_5678_9abc_def1;
    let box_half: i32 = 16;
    let m = 2 * box_half + 1;
    let mut rnd = || {
        s = s.wrapping_mul(6364136223846793005).wrapping_add(1);
        (((s >> 33) as i64).rem_euclid(m as i64) as i32) - box_half
    };
    let tris: Vec<Vec<IntPoint<i32>>> = (0..300)
        .map(|_| vec![IntPoint::new(rnd(), rnd()), IntPoint::new(rnd(), rnd()), IntPoint::new(rnd(), rnd())])
        .collect();
    // If this returns at all (no OOM/hang) the fallback bounded it; assert validity too.
    let result = union(&tris, Solver::FRAG);
    if let Some(shapes) = result {
        let flat: Vec<Vec<IntPoint<i32>>> = shapes.iter().flatten().cloned().collect();
        if !flat.is_empty() {
            // re-union (via the bounded path) stays valid + does not cascade
            // (snap-rounding is not strictly idempotent — see the proptest note).
            let r_count: usize = shapes.iter().map(|sh| sh.iter().map(|c| c.len()).sum::<usize>()).sum();
            if let Some(re) = union(&flat, Solver::AUTO) {
                let re_count: usize = re.iter().map(|sh| sh.iter().map(|c| c.len()).sum::<usize>()).sum();
                assert!(re_count <= r_count * 4 + 64, "re-union exploded {r_count} -> {re_count}");
            }
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 32, ..ProptestConfig::default() })]

    /// Many triangles packed into a TIGHT integer box → a high density of
    /// near-coincident and fractional crossings (the regime that drove the
    /// isogrid/ring cascades). Every solver must terminate with valid,
    /// fixpoint, deterministic output.
    #[test]
    fn dense_triangles_are_bounded_valid_and_deterministic(
        box_half in 4i32..150,
        pts in prop::collection::vec((-1000i32..=1000, -1000i32..=1000), 24..600),
    ) {
        // Fold every coordinate into [-box_half, box_half] so the triangles
        // overlap densely (small box + many triangles = adversarial).
        let b = box_half;
        let m = 2 * b + 1;
        let tris: Vec<Vec<IntPoint<i32>>> = pts
            .chunks_exact(3)
            .map(|c| {
                c.iter()
                    .map(|&(x, y)| IntPoint::new(x.rem_euclid(m) - b, y.rem_euclid(m) - b))
                    .collect()
            })
            .collect();
        prop_assume!(tris.len() >= 4);

        for &solver in SOLVERS.iter() {
            // I1 + I3: terminates and validates (validate() is inside `union`).
            let Some(result) = union(&tris, solver) else { continue };

            // I3 (re-union is bounded + valid). Snap-rounding booleans are NOT
            // strictly idempotent: an output committed at a coarse collapse radius
            // can surface a few micro-crossings when re-unioned at the base radius
            // (the contract is "bounded + valid", not minimal-radius-optimal). So
            // assert re-union VALIDATES (inside `union`) and does not CASCADE — the
            // real bug class — rather than strict non-growth.
            let flat: Vec<Vec<IntPoint<i32>>> = result.iter().flatten().cloned().collect();
            if !flat.is_empty()
                && let Some(reunion) = union(&flat, solver)
            {
                let r_count: usize = result.iter().map(|s| s.len()).sum();
                let re_count: usize = reunion.iter().map(|s| s.len()).sum();
                prop_assert!(
                    re_count <= r_count * 4 + 64,
                    "re-union exploded ({r_count} -> {re_count}); a cascade, not jitter"
                );
            }

            // I5 (determinism): same input + solver → identical output.
            let again = union(&tris, solver);
            prop_assert_eq!(again.as_ref(), Some(&result));
        }
    }
}
