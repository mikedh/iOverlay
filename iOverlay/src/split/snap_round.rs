//! One-pass hot-pixel snap-rounding (Hobby / Iterated Snap Rounding) — the
//! correct-by-construction replacement for the iterative `detect → snap-crossing
//! → split → re-detect` split solver and its convergence guard.
//!
//! ## Why
//!
//! The iterative solver rounds a crossing to the nearest grid point, which is
//! ON-GRID but OFF-LINE, and splits only the two crossing segments there. The
//! off-line residue gets re-crossed by nearby segments next pass → cascade
//! (isogrid/ring). Hobby snap-rounding cures it: a crossing defines a *hot pixel*
//! (the unit grid cell around the rounded point), and EVERY segment passing
//! through that cell is rerouted through the cell's single center vertex. Segments
//! sharing a pixel then share the exact vertex — no off-line residue — so the
//! output is a valid planar arrangement (no transversal crossings) in ONE pass,
//! terminating by construction. No radius ramp, no guard, full finest-grid fidelity.
//!
//! ## Pipeline (drop-in for `SplitSolver::split`; same output contract)
//!
//! 1. **Collect hot pixels** — the set of integer points H = {segment endpoints}
//!    ∪ {round(crossing) for every pairwise intersection}. Reuse
//!    [`CrossSolver::cross_point`] for the exact intersection and `GridLayout`
//!    binning to enumerate candidate pairs (avoids O(n²) on large inputs).
//! 2. **Index** H spatially (bin by x via `GridLayout`) for the reroute queries.
//! 3. **Reroute** each input segment: collect the hot pixels whose unit square it
//!    intersects, ordered along the segment, and replace it by the polyline
//!    through those pixels' centers. (Endpoints are hot pixels, so they bound the
//!    polyline.)
//! 4. **Emit** each polyline edge via `Segment::create_and_validate_with_data`,
//!    chaining `data.split(EdgeDataSplit{a,p,b})` (the multi-point pattern from
//!    `solver.rs::apply`), so winding `count` + edge `data` flow through.
//! 5. **Finalize** — `sort_by_ab` + `merge_if_needed_with_store` (drop
//!    zero-length / empty-count, merge exact dups). This is the exact contract
//!    `build_graph` consumes (see `solver.rs::split_segments_with_store`).
//!
//! One pass yields a valid arrangement (Hobby). A rerouted segment can enter a
//! hot pixel it wasn't originally assigned to; if `build_graph` ever rejects the
//! one-pass result, a SINGLE bounded ISR round (re-collect crossings of the
//! rerouted edges, re-route) fixes it — never an unbounded loop.
//!
//! STATUS: scaffold. The collect/index/finalize reuse existing primitives; the
//! reroute (unit-square segment traversal in exact integer arithmetic) is the
//! net-new core still to implement + verify against the full test oracle. Gated
//! OFF by `solver::USE_SNAP_ROUND` so the committed scoped-gate stays the default
//! until this is proven.

// NOTE (scaffold): imports + the impl are added incrementally as the pipeline is
// built; kept minimal here so the crate compiles with the switch OFF.
