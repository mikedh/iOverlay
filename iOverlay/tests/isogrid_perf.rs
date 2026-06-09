//! Regression guard for the "isogrid" union explosion.
//!
//! `tests/fixtures/isogrid_union.json` is the EXACT input rmesh fed to a single
//! boolean union when projecting a CAD isogrid lattice: ~6,968 small triangles
//! (~20,940 segments) tiling a regular grid floor, with thousands of
//! near-coincident shared edges (independent per-face quantization + duplicate
//! face-seam vertices). On the unfixed split solver this union never terminates
//! (segment count explodes ~10×/iteration in `tree_split`'s snap-rounding loop;
//! it tripped rmesh's 90s/job budget).
//!
//! The fix is a convergence guard in the split solver: when intersection marks
//! stop shrinking, the snap radius escalates to resolve the near-coincident
//! geometry instead of cascading. This replays the union directly (no GPU, no
//! rmesh) at full `HIGH` precision so the fix iterates as a sub-second
//! `cargo test`.

use std::time::Instant;

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::adapter::FloatPointAdapter;
use i_overlay::i_float::float::rect::FloatRect;
use serde::Deserialize;

#[derive(Deserialize)]
struct Fixture {
    contours: Vec<Vec<[f64; 2]>>,
}

#[test]
fn isogrid_union_does_not_explode() {
    let raw = include_str!("fixtures/isogrid_union.json");
    let fx: Fixture = serde_json::from_str(raw).expect("parse isogrid fixture");
    assert!(fx.contours.len() > 4000, "fixture should be the dense grid");

    // Same 2^29 adapter rmesh builds (HIGH precision — NOT coarsened).
    let (mut min_x, mut min_y, mut max_x, mut max_y) =
        (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for c in &fx.contours {
        for p in c {
            min_x = min_x.min(p[0]);
            min_y = min_y.min(p[1]);
            max_x = max_x.max(p[0]);
            max_y = max_y.max(p[1]);
        }
    }
    let pad = (max_x - min_x).max(max_y - min_y).max(1e-12) * 1e-6;
    let adapter: FloatPointAdapter<[f64; 2], i32> = FloatPointAdapter::new(FloatRect {
        min_x: min_x - pad,
        max_x: max_x + pad,
        min_y: min_y - pad,
        max_y: max_y + pad,
    });

    let total_pts: usize = fx.contours.iter().map(Vec::len).sum();
    let mut overlay: Overlay<i32> = Overlay::new(total_pts);
    for c in &fx.contours {
        let ic: Vec<_> = c.iter().map(|p| adapter.float_to_int(p)).collect();
        overlay.add_contour(&ic, ShapeType::Subject);
    }

    let t = Instant::now();
    let shapes = overlay.overlay(OverlayRule::Subject, FillRule::Positive);
    let elapsed = t.elapsed();
    eprintln!(
        "[isogrid] union of {} contours ({} pts) -> {} shapes in {:?}",
        fx.contours.len(),
        total_pts,
        shapes.len(),
        elapsed,
    );

    assert!(!shapes.is_empty(), "union should produce the grid outline");
    assert!(
        elapsed.as_secs_f64() < 5.0,
        "isogrid union took {elapsed:?} — split-solver convergence guard not working (expected < 5s)"
    );
}
