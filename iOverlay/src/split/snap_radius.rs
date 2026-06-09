use crate::core::solver::Solver;
use i_float::int::number::int::IntNumber;
use i_float::int::number::wide_int::WideIntNumber;

/// Radius ceiling (`2^60`). Any radius at/above the coordinate extent collapses
/// all near-coincident geometry identically, so this is the convergence guard's
/// "best effort" cap; it never grows past here.
const MAX_RADIUS_EXP: usize = 60;

pub(super) struct SnapRadius {
    current: usize,
    step: usize,
}

impl SnapRadius {
    pub(super) fn increment(&mut self) {
        self.current = MAX_RADIUS_EXP.min(self.current + self.step);
    }

    /// Jump straight to the ceiling. Used by the convergence guard when a
    /// doubling didn't reduce the snap-rounding count: crawling bit-by-bit to
    /// the collapse radius would cost a full (≈O(n²)) pass per step (the
    /// "ring" case, ~59 no-op passes), and the split is only ever committed at
    /// the ceiling anyway — so jumping here is output-identical, just faster.
    pub(super) fn set_maxed(&mut self) {
        self.current = MAX_RADIUS_EXP;
    }

    /// True once the radius has reached its ceiling and can no longer grow —
    /// the convergence guard stops escalating here and commits its best effort.
    pub(super) fn is_maxed(&self) -> bool {
        self.current >= MAX_RADIUS_EXP
    }

    pub(super) fn radius<I: IntNumber>(&self) -> I::Wide {
        I::Wide::ONE << self.current as u32
    }
}

impl Solver {
    pub(super) fn snap_radius(&self) -> SnapRadius {
        SnapRadius {
            current: self.precision.start,
            step: self.precision.progression,
        }
    }
}
