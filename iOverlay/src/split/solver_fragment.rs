use crate::core::edge_data::OverlayEdgeData;
use crate::core::solver::Solver;
use crate::segm::segment::Segment;
use crate::segm::winding::WindingCount;
use crate::split::convergence::{ConvergenceGuard, GuardAction, marks_cap};
use crate::split::cross_solver::{CrossSolver, CrossType, EndMask};
use crate::split::fragment::Fragment;
use crate::split::grid_layout::{BorderVSegment, FragmentBuffer, GridLayout};
use crate::split::line_mark::LineMark;
use crate::split::snap_radius::SnapRadius;
use crate::split::solver::SplitSolver;
use alloc::vec::Vec;
use i_float::int::number::int::IntNumber;
use i_key_sort::sort::key::SortKey;
use i_tree::{Expiration, LayoutNumber};

impl<I> SplitSolver<I>
where
    I: IntNumber + Expiration + LayoutNumber + SortKey,
{
    pub(super) fn fragment_split<C: WindingCount, D: OverlayEdgeData<C>>(
        &mut self,
        snap_radius: SnapRadius,
        segments: &mut Vec<Segment<C, I, D>>,
        solver: &Solver,
        store: &mut D::Store,
    ) -> bool {
        let layout =
            if let Some(layout) = GridLayout::new(segments.iter().map(|it| it.x_segment), segments.len()) {
                layout
            } else {
                return self.tree_split(snap_radius, segments, solver, store);
            };

        let mut reusable_buffer = Vec::new();
        let mut buffer = FragmentBuffer::new(layout);

        let mut need_to_fix = true;
        let mut any_intersection = false;

        let mut snap_radius = snap_radius;
        let mut guard = ConvergenceGuard::new(segments.len());

        while need_to_fix && segments.len() > 2 {
            self.marks.clear();

            buffer.init_fragment_buffer(segments.iter().map(|it| it.x_segment));
            for (i, segment) in segments.iter().enumerate() {
                buffer.add_segment(i, segment.x_segment);
            }

            // Cap the per-pass marks: dense collinear overlap makes `bin_split`
            // O(K²) in marks with `round_count`=0 (invisible to the convergence
            // guard). If we hit the cap the grid solver can't bound this input —
            // hand the current segments to `tree_split`, whose expiring sweep is
            // bounded on dense overlap. (Mirrors the `list_split → tree_split`
            // fallback; the fallback is always correct, so the cap is generous.)
            let cap = marks_cap(segments.len());
            let round_count = self.process(snap_radius.radius::<I>(), &mut buffer, solver, cap);
            if self.marks.len() >= cap {
                return self.tree_split(snap_radius, segments, solver, store);
            }
            need_to_fix = round_count != 0;

            #[cfg(debug_assertions)]
            debug_assert!(buffer.is_on_border_sorted());
            let mut j = 0;
            while j < buffer.on_border.len() {
                let j0 = j;
                let x = buffer.on_border[j].x;
                j += 1;
                while j < buffer.on_border.len() && x == buffer.on_border[j].x {
                    j += 1;
                }

                let index = buffer.layout.index(x);
                if let Some(fragments) = buffer.groups.get(index) {
                    self.on_border_split(x, fragments, &mut buffer.on_border[j0..j]);
                }
            }

            if self.marks.is_empty() {
                return any_intersection;
            }

            buffer.clear();

            // Convergence policy (see `split::convergence`; shared with tree_split).
            if let GuardAction::Escalate = guard.decide(round_count, segments.len(), &mut snap_radius) {
                need_to_fix = true;
                continue;
            }

            any_intersection = true;
            self.apply(segments, &mut reusable_buffer, solver, store);

            snap_radius.increment();
            guard.note_applied(segments.len(), &mut snap_radius);
        }

        any_intersection
    }

    /// Runs intersection detection over every grid bin and returns the number of
    /// crossings that had to be snap-rounded (the convergence-guard signal).
    /// Stops accumulating once `self.marks` reaches `cap` (the dense-overlap
    /// backstop — the caller then falls back to `tree_split`).
    #[inline]
    fn process(
        &mut self,
        radius: I::Wide,
        buffer: &mut FragmentBuffer<I>,
        _solver: &Solver,
        cap: usize,
    ) -> usize {
        #[cfg(feature = "allow_multithreading")]
        {
            if _solver.multithreading.is_some() {
                return self.parallel_split(radius, buffer, cap);
            }
        }

        self.serial_split(radius, buffer, cap)
    }

    #[inline]
    fn serial_split(&mut self, radius: I::Wide, buffer: &mut FragmentBuffer<I>, cap: usize) -> usize {
        let mut round_count = 0;
        for group in buffer.groups.iter_mut() {
            if group.is_empty() {
                continue;
            }
            round_count += Self::bin_split(radius, group, &mut self.marks, cap);
            if self.marks.len() >= cap {
                break;
            }
        }
        round_count
    }

    #[cfg(feature = "allow_multithreading")]
    fn parallel_split(&mut self, radius: I::Wide, buffer: &mut FragmentBuffer<I>, cap: usize) -> usize {
        use rayon::iter::IntoParallelRefMutIterator;
        use rayon::iter::ParallelIterator;

        struct TaskResult<I: IntNumber> {
            round_count: usize,
            marks: Vec<LineMark<I>>,
        }

        debug_assert!(!buffer.groups.is_empty(), "groups.len() >= 1");
        let marks_capacity = self.marks.capacity() / buffer.groups.len();

        let results: Vec<TaskResult<I>> = buffer
            .groups
            .par_iter_mut()
            .map(|group| {
                let mut marks = Vec::with_capacity(marks_capacity);
                // Each task caps its own marks; the caller checks the merged
                // total against `cap` and falls back to tree_split on overflow.
                let round_count = Self::bin_split(radius, group, &mut marks, cap);
                TaskResult { round_count, marks }
            })
            .collect();

        let mut round_count = 0;
        let mut size = 0;
        for result in results.iter() {
            round_count += result.round_count;
            size += result.marks.len();
        }

        if size == 0 {
            return 0;
        }

        if self.marks.capacity() < size {
            let additional = size - self.marks.capacity();
            self.marks.reserve(additional);
        }

        for mut result in results.into_iter() {
            self.marks.append(&mut result.marks);
        }

        round_count
    }

    /// Returns the number of crossings in this bin that had to be snap-rounded.
    /// Bails out once `marks` reaches `cap` — a dense bin's nested loop is O(K²)
    /// in marks (collinear overlaps emit up to 4 each), so the cap bounds the
    /// marks vector for any input; the caller then falls back to `tree_split`.
    fn bin_split(
        radius: I::Wide,
        fragments: &mut [Fragment<I>],
        marks: &mut Vec<LineMark<I>>,
        cap: usize,
    ) -> usize {
        if fragments.len() < 2 {
            return 0;
        }

        fragments.sort_unstable_by_key(|a| a.rect.min_y);

        let mut round_count = 0;

        for (i, fi) in fragments.iter().enumerate().take(fragments.len() - 1) {
            if marks.len() >= cap {
                break;
            }
            for fj in fragments.iter().skip(i + 1) {
                if fi.rect.max_y < fj.rect.min_y {
                    break;
                }
                if !fi.rect.is_intersect_border_include(&fj.rect) {
                    continue;
                }

                // MARK: the intersection, ensuring the right order for deterministic results

                let is_round = if fi.x_segment < fj.x_segment {
                    Self::cross_fragments(fi, fj, radius, marks)
                } else {
                    Self::cross_fragments(fj, fi, radius, marks)
                };

                round_count += is_round as usize;
            }
        }

        round_count
    }

    fn on_border_split(
        &mut self,
        border_x: I,
        fragments: &[Fragment<I>],
        vertical_segments: &mut [BorderVSegment<I>],
    ) {
        let mut points = Vec::new();
        for fragment in fragments.iter() {
            if fragment.x_segment.b.x == border_x {
                points.push(fragment.x_segment.b)
            }
        }

        if points.is_empty() {
            return;
        }

        points.sort_unstable_by_key(|p0| p0.y);
        vertical_segments.sort_by_key(|s0| s0.y_range.min);

        let mut i = 0;
        for s in vertical_segments.iter() {
            while i < points.len() && points[i].y <= s.y_range.min {
                i += 1;
            }
            let mut j = i;
            while j < points.len() && points[j].y < s.y_range.max {
                self.marks.push(LineMark {
                    index: s.id,
                    point: points[j],
                });
                j += 1;
            }
        }
    }

    fn cross_fragments(
        fi: &Fragment<I>,
        fj: &Fragment<I>,
        radius: I::Wide,
        marks: &mut Vec<LineMark<I>>,
    ) -> bool {
        let cross = if let Some(cross) = CrossSolver::<I>::cross(&fi.x_segment, &fj.x_segment, radius) {
            cross
        } else {
            return false;
        };

        let r = I::from_wide(radius);

        match cross.cross_type {
            CrossType::Overlay => {
                let mask = CrossSolver::<I>::collinear(&fi.x_segment, &fj.x_segment);
                if mask == 0 {
                    return false;
                }

                if !(fi.rect.contains_with_radius(fi.x_segment.a, r)
                    || fj.rect.contains_with_radius(fi.x_segment.a, r))
                {
                    return false;
                }

                if mask.is_target_a() {
                    marks.push(LineMark {
                        index: fj.index,
                        point: fi.x_segment.a,
                    });
                }

                if mask.is_target_b() {
                    marks.push(LineMark {
                        index: fj.index,
                        point: fi.x_segment.b,
                    });
                }

                if mask.is_other_a() {
                    marks.push(LineMark {
                        index: fi.index,
                        point: fj.x_segment.a,
                    });
                }

                if mask.is_other_b() {
                    marks.push(LineMark {
                        index: fi.index,
                        point: fj.x_segment.b,
                    });
                }
            }
            _ => {
                if !fi.rect.contains_with_radius(cross.point, r)
                    || !fj.rect.contains_with_radius(cross.point, r)
                {
                    return false;
                }

                match cross.cross_type {
                    CrossType::Pure => {
                        marks.push(LineMark {
                            index: fi.index,
                            point: cross.point,
                        });
                        marks.push(LineMark {
                            index: fj.index,
                            point: cross.point,
                        });
                    }
                    CrossType::TargetEnd => {
                        marks.push(LineMark {
                            index: fj.index,
                            point: cross.point,
                        });
                    }
                    CrossType::OtherEnd => {
                        marks.push(LineMark {
                            index: fi.index,
                            point: cross.point,
                        });
                    }
                    _ => {}
                }
            }
        }

        cross.is_round
    }
}
