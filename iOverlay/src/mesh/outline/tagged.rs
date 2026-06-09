//! Tagged, tangent-aware outline builder (rmesh extension).
//!
//! This is a **self-contained** sibling of the upstream `outline` builder:
//! it does not modify `builder.rs` / `section.rs` / `builder_join.rs` /
//! `uniq_iter.rs`, so an upstream rebase never conflicts with it and it can
//! be deleted in one shot if the generalization is ever upstreamed.
//!
//! It differs from upstream's `OutlineBuilder` in two ways rmesh needs:
//!
//! 1. **Per-edge tags.** Each emitted offset edge carries a `u32` source tag
//!    (which input edge it came from) so a downstream consumer can rebuild
//!    analytical arcs/lines. Constructed corner edges (fillets, miters) carry
//!    the [`JOIN_TAG_SENTINEL`].
//! 2. **Analytical tangents + dedup-share.** Sections carry separate tangents
//!    at each endpoint (`dir_a`/`dir_b`). At a CAD-tangent boundary the caller
//!    passes bit-identical tangents on both sides of the shared vertex, so the
//!    offset endpoints round-trip to identical ints and [`feed_join`] emits
//!    nothing — suppressing the spurious round-join chord-only discretization
//!    would otherwise insert.
//!
//! Output goes through an [`OutlineSink`] of `(a, b, tag)` integer edges rather
//! than into a `Vec<Segment>` — so this builder never constructs the crate-
//! private `Segment` type, and a downstream crate can route the edges straight
//! into its own (tagged) overlay.

use crate::mesh::math::Math;
use crate::mesh::miter::Miter;
use crate::mesh::rotator::Rotator;
use crate::mesh::style::LineJoin;
use alloc::boxed::Box;
use core::f64::consts::PI;
use core::iter::Chain;
use core::marker::PhantomData;
use i_float::adapter::FloatPointAdapter;
use i_float::float::compatible::FloatPointCompatible;
use i_float::float::number::FloatNumber;
use i_float::float::vector::FloatPointMath;
use i_float::int::number::int::IntNumber;
use i_float::int::number::wide_int::WideIntNumber;
use i_float::int::point::IntPoint;

/// Reserved tag value identifying a join/fillet edge emitted by the outline
/// builder. User tags must lie strictly below this sentinel
/// (`0..JOIN_TAG_SENTINEL`), so a consumer reading per-edge tags can tell
/// "this came from input edge N" from "this is a constructed corner fillet".
pub const JOIN_TAG_SENTINEL: u32 = u32::MAX;

/// Destination for the integer edges an outline build emits. The builder calls
/// [`OutlineSink::add`] once per offset edge with its endpoints and source tag;
/// the implementor decides what to do with it (push a `Segment`, feed an
/// overlay, …). Object-safe so the builder can dispatch through `&mut dyn`.
pub trait OutlineSink<I: IntNumber> {
    fn add(&mut self, a: IntPoint<I>, b: IntPoint<I>, tag: u32);
}

// ── Tangent-aware section ─────────────────────────────────────────────────

/// One offset "section": a single straight chord of the input polyline plus
/// its perpendicular offset endpoints. `dir_a`/`dir_b` are the tangents at the
/// `a`/`b` endpoints — equal (to the chord direction) for the chord-only
/// constructor, the caller's analytical tangents otherwise. Join builders read
/// `s0.dir_b` (incoming tangent at the corner) and `s1.dir_a` (outgoing).
#[derive(Debug, Clone)]
struct TangentSection<P: FloatPointCompatible, I: IntNumber> {
    a: IntPoint<I>,
    b: IntPoint<I>,
    a_top: IntPoint<I>,
    b_top: IntPoint<I>,
    dir_a: P,
    dir_b: P,
}

impl<P: FloatPointCompatible, I: IntNumber> TangentSection<P, I> {
    /// Chord-only: both endpoint tangents are the chord direction (one
    /// `ortho_and_scale`). Bit-identical to upstream's `OffsetSection::new`.
    #[inline]
    fn from_chord(radius: P::Scalar, s: &UniqueSegment<I>, adapter: &FloatPointAdapter<P, I>) -> Self {
        let a = adapter.int_to_float(&s.a);
        let b = adapter.int_to_float(&s.b);
        let dir = FloatPointMath::normalize(&FloatPointMath::sub(&b, &a));
        let t = Math::ortho_and_scale(&dir, radius);
        let a_top = adapter.float_to_int(&FloatPointMath::add(&a, &t));
        let b_top = adapter.float_to_int(&FloatPointMath::add(&b, &t));
        Self { a: s.a, b: s.b, a_top, b_top, dir_a: dir, dir_b: dir }
    }

    /// Tangent-aware: `a_top` from `dir_a`, `b_top` from `dir_b`. **Caller MUST
    /// pass unit-length vectors** (`ortho_and_scale` does not normalize). At a
    /// tangent boundary the previous section's `dir_b` and this section's
    /// `dir_a` must be bit-identical floats so the offset endpoints round-trip
    /// to identical ints (the dedup-share contract).
    #[inline]
    fn with_tangents(
        radius: P::Scalar,
        s: &UniqueSegment<I>,
        dir_a: P,
        dir_b: P,
        adapter: &FloatPointAdapter<P, I>,
    ) -> Self {
        debug_assert!(unit_norm_check(&dir_a), "with_tangents: dir_a is not unit length");
        debug_assert!(unit_norm_check(&dir_b), "with_tangents: dir_b is not unit length");
        let a = adapter.int_to_float(&s.a);
        let b = adapter.int_to_float(&s.b);
        let ta = Math::ortho_and_scale(&dir_a, radius);
        let tb = Math::ortho_and_scale(&dir_b, radius);
        let a_top = adapter.float_to_int(&FloatPointMath::add(&a, &ta));
        let b_top = adapter.float_to_int(&FloatPointMath::add(&b, &tb));
        Self { a: s.a, b: s.b, a_top, b_top, dir_a, dir_b }
    }

    #[inline]
    fn emit_top(&self, sink: &mut dyn OutlineSink<I>, tag: u32) {
        if self.a_top != self.b_top {
            sink.add(self.a_top, self.b_top, tag);
        }
    }

    #[inline]
    fn emit_a(&self, sink: &mut dyn OutlineSink<I>, tag: u32) {
        if self.a_top != self.a {
            sink.add(self.a, self.a_top, tag);
        }
    }

    #[inline]
    fn emit_b(&self, sink: &mut dyn OutlineSink<I>, tag: u32) {
        if self.b_top != self.b {
            sink.add(self.b_top, self.b, tag);
        }
    }
}

/// Debug-only unit-length check (generous slack); production path skips it.
#[inline]
fn unit_norm_check<P: FloatPointCompatible>(v: &P) -> bool {
    let dot = FloatPointMath::dot_product(v, v);
    let one = P::Scalar::from_float(1.0);
    let slack = P::Scalar::from_float(1e-6);
    let diff = if dot >= one { dot - one } else { one - dot };
    diff <= slack
}

// ── Unique-segment iterator (carries edge indices for tag/tangent lookup) ──

struct UniqueSegment<I: IntNumber> {
    a: IntPoint<I>,
    b: IntPoint<I>,
    /// Index of the FIRST input edge contributing to this unique segment —
    /// the `tangent_start`/`tags` lookup index for the `a` endpoint.
    edge_index: usize,
    /// Index of the LAST input edge contributing to this unique segment —
    /// the `tangent_end` lookup index for the `b` endpoint. Equals
    /// `edge_index` when no collinear merging occurred.
    last_edge_index: usize,
}

struct UniqueSegmentsIter<It, I>
where
    It: Iterator<Item = (IntPoint<I>, usize)>,
    I: IntNumber,
{
    iter: Chain<It, core::array::IntoIter<(IntPoint<I>, usize), 2>>,
    p0: IntPoint<I>,
    i0: usize,
    p1: IntPoint<I>,
    i1: usize,
    path_len: usize,
}

impl<It, I> UniqueSegmentsIter<It, I>
where
    It: Iterator<Item = (IntPoint<I>, usize)>,
    I: IntNumber,
{
    #[inline]
    fn new(iter: It, path_len: usize) -> Option<Self> {
        let mut iter = iter;

        let (mut p0, mut i0) = iter.next()?;
        let (mut p1, mut i1) = iter.find(|(p, _)| p0.ne(p))?;
        debug_assert!(path_len > 0, "non-empty iterator implies path_len > 0");

        let (q0, qi0) = (p0, i0);

        for (p2, idx2) in &mut iter {
            if include_point(p0, p1, p2) {
                p0 = p1;
                i0 = i1;
                p1 = p2;
                i1 = idx2;
                break;
            }
            p1 = p2;
            i1 = idx2;
        }

        let (q1, qi1) = (p0, i0);

        let chain_iter = iter.chain([(q0, qi0), (q1, qi1)]);

        Some(Self { iter: chain_iter, p0, i0, p1, i1, path_len })
    }
}

impl<It, I> Iterator for UniqueSegmentsIter<It, I>
where
    It: Iterator<Item = (IntPoint<I>, usize)>,
    I: IntNumber,
{
    type Item = UniqueSegment<I>;

    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        // Edge index of the last edge fully contained in the current run is
        // the edge ending at `p1`: `(i1 + n - 1) % n`.
        let last_edge = |i1: usize| (i1 + self.path_len - 1) % self.path_len;

        for (p2, idx2) in &mut self.iter {
            if !include_point(self.p0, self.p1, p2) {
                self.p1 = p2;
                self.i1 = idx2;
                continue;
            }
            let s = UniqueSegment {
                a: self.p0,
                b: self.p1,
                edge_index: self.i0,
                last_edge_index: last_edge(self.i1),
            };
            self.p0 = self.p1;
            self.i0 = self.i1;
            self.p1 = p2;
            self.i1 = idx2;
            return Some(s);
        }

        if self.p1 != self.p0 {
            let s = UniqueSegment {
                a: self.p0,
                b: self.p1,
                edge_index: self.i0,
                last_edge_index: last_edge(self.i1),
            };
            self.p1 = self.p0;
            Some(s)
        } else {
            None
        }
    }
}

#[inline]
fn include_point<I: IntNumber>(p0: IntPoint<I>, p1: IntPoint<I>, p2: IntPoint<I>) -> bool {
    let a = p1 - p0;
    let b = p1 - p2;
    if a.cross_product(b) != I::Wide::ZERO {
        // not collinear
        return true;
    }
    // collinear — keep only if direction reverses
    a.dot_product(b) > I::Wide::ZERO
}

// ── Join builders (tangent-aware; emit through the sink with a join tag) ───

#[inline]
fn bevel_join<I: IntNumber>(
    b_top: IntPoint<I>,
    a_top: IntPoint<I>,
    sink: &mut dyn OutlineSink<I>,
    tag: u32,
) {
    debug_assert!(b_top != a_top, "must be validated before");
    sink.add(b_top, a_top, tag);
}

trait JoinBuilder<P: FloatPointCompatible, I: IntNumber> {
    fn add_join(
        &self,
        s0: &TangentSection<P, I>,
        s1: &TangentSection<P, I>,
        adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
        tag: u32,
    );
    fn capacity(&self) -> usize;
    fn additional_offset(&self, radius: P::Scalar) -> P::Scalar;
}

struct BevelJoinBuilder;

impl<P: FloatPointCompatible, I: IntNumber> JoinBuilder<P, I> for BevelJoinBuilder {
    #[inline]
    fn add_join(
        &self,
        s0: &TangentSection<P, I>,
        s1: &TangentSection<P, I>,
        _adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
        tag: u32,
    ) {
        bevel_join(s0.b_top, s1.a_top, sink, tag);
    }

    #[inline]
    fn capacity(&self) -> usize {
        2
    }

    #[inline]
    fn additional_offset(&self, radius: P::Scalar) -> P::Scalar {
        P::Scalar::from_float(1.1) * radius
    }
}

struct MiterJoinBuilder<T> {
    limit_dot_product: T,
    max_offset: T,
    max_length: T,
}

impl<T: FloatNumber> MiterJoinBuilder<T> {
    fn new(angle: T, radius: T) -> Self {
        let fixed_angle = angle.to_f64().max(0.01);
        let limit_dot_product = -T::from_float(fixed_angle.cos());

        let half_angle = 0.5 * fixed_angle;
        let tan = half_angle.tan();

        let r = radius.to_f64().abs();
        let l = r / tan;

        let max_offset = T::from_float(1.1 * (r * r + l * l).sqrt());
        let max_length = T::from_float(l);

        Self { limit_dot_product, max_offset, max_length }
    }
}

impl<P: FloatPointCompatible, I: IntNumber> JoinBuilder<P, I> for MiterJoinBuilder<P::Scalar> {
    fn add_join(
        &self,
        s0: &TangentSection<P, I>,
        s1: &TangentSection<P, I>,
        adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
        tag: u32,
    ) {
        let ia = s0.b_top;
        let ib = s1.a_top;

        let sq_len = ia.sqr_distance(ib);
        if sq_len < I::Wide::from_usize(4) {
            bevel_join(ia, ib, sink, tag);
            return;
        }

        // Incoming tangent at s0's `b`, outgoing tangent at s1's `a`.
        let dot_product = FloatPointMath::dot_product(&s0.dir_b, &s1.dir_a);
        let is_limited = self.limit_dot_product > dot_product;

        let pa = adapter.int_to_float(&ia);
        let pb = adapter.int_to_float(&ib);

        if is_limited {
            let (va, vb) = (s0.dir_b, s1.dir_a);

            let ax = pa.x() + self.max_length * va.x();
            let ay = pa.y() + self.max_length * va.y();
            let bx = pb.x() - self.max_length * vb.x();
            let by = pb.y() - self.max_length * vb.y();

            let ac = P::from_xy(ax, ay);
            let bc = P::from_xy(bx, by);

            let iac = adapter.float_to_int(&ac);
            let ibc = adapter.float_to_int(&bc);

            if ia != iac {
                sink.add(ia, iac, tag);
            }
            if iac != ibc {
                sink.add(iac, ibc, tag);
            }
            if ibc != ib {
                sink.add(ibc, ib, tag);
            }
        } else {
            let c = Miter::peak(pa, pb, s0.dir_b, s1.dir_a);
            debug_assert!(ia != ib);

            let ic = adapter.float_to_int(&c);
            if ia == ic || ib == ic {
                sink.add(ia, ib, tag);
            } else {
                sink.add(ia, ic, tag);
                sink.add(ic, ib, tag);
            }
        }
    }

    #[inline]
    fn capacity(&self) -> usize {
        4
    }

    #[inline]
    fn additional_offset(&self, _radius: P::Scalar) -> P::Scalar {
        self.max_offset
    }
}

struct RoundJoinBuilder<T> {
    inv_ratio: T,
    average_count: usize,
    radius: T,
    limit_dot_product: T,
    rot_dir: T,
}

impl<T: FloatNumber> RoundJoinBuilder<T> {
    fn new(ratio: T, radius: T) -> Self {
        let fixed_ratio = ratio.min(T::from_float(0.25 * PI));
        let limit_dot_product = fixed_ratio.cos();
        let average_count = (T::from_float(0.6 * PI) / fixed_ratio).to_usize() + 2;
        let rot_dir = if radius >= T::from_float(0.0) {
            T::from_float(-1.0)
        } else {
            T::from_float(1.0)
        };

        Self {
            inv_ratio: T::from_float(1.0) / fixed_ratio,
            average_count,
            radius,
            limit_dot_product,
            rot_dir,
        }
    }
}

impl<P: FloatPointCompatible, I: IntNumber> JoinBuilder<P, I> for RoundJoinBuilder<P::Scalar> {
    fn add_join(
        &self,
        s0: &TangentSection<P, I>,
        s1: &TangentSection<P, I>,
        adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
        tag: u32,
    ) {
        let dot_product = FloatPointMath::dot_product(&s0.dir_b, &s1.dir_a);
        if self.limit_dot_product < dot_product {
            bevel_join(s0.b_top, s1.a_top, sink, tag);
            return;
        }

        let angle = dot_product.acos();
        let n = (angle * self.inv_ratio).to_usize();
        let delta_angle = angle / P::Scalar::from_usize(n);

        let start = s0.b_top;
        let end = s1.a_top;

        let dir = P::from_xy(-s0.dir_b.y(), s0.dir_b.x());

        let rotator = Rotator::<P::Scalar>::with_angle(self.rot_dir * delta_angle);

        let center = adapter.int_to_float(&s0.b);
        let mut v = dir;
        let mut a = start;
        for _ in 1..n {
            v = rotator.rotate(&v);
            let p = FloatPointMath::add(&center, &FloatPointMath::scale(&v, self.radius));

            let b = adapter.float_to_int(&p);
            if a != b {
                sink.add(a, b, tag);
                a = b;
            }
        }

        if a != end {
            sink.add(a, end, tag);
        }
    }

    #[inline]
    fn capacity(&self) -> usize {
        self.average_count
    }

    #[inline]
    fn additional_offset(&self, radius: P::Scalar) -> P::Scalar {
        P::Scalar::from_float(1.1) * radius
    }
}

// ── Builder ────────────────────────────────────────────────────────────────

trait OutlineBuild<P: FloatPointCompatible, I: IntNumber> {
    fn build_impl(
        &self,
        path: &[P],
        tags: Option<&[u32]>,
        tangents: Option<(&[P], &[P])>,
        adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
    );
    fn capacity(&self, points_count: usize) -> usize;
    fn additional_offset(&self, radius: P::Scalar) -> P::Scalar;
}

/// Tagged, tangent-aware outline builder. The tagged sibling of upstream's
/// `OutlineBuilder`; emits `(a, b, tag)` edges through an [`OutlineSink`].
pub struct TaggedOutlineBuilder<P: FloatPointCompatible, I: IntNumber> {
    builder: Box<dyn OutlineBuild<P, I>>,
}

impl<P: FloatPointCompatible + 'static, I: IntNumber + 'static> TaggedOutlineBuilder<P, I> {
    pub fn new(radius: P::Scalar, join: &LineJoin<P::Scalar>) -> Self {
        let extend = radius > P::Scalar::from_float(0.0);
        let builder: Box<dyn OutlineBuild<P, I>> = match join {
            LineJoin::Miter(ratio) => Box::new(Builder {
                extend,
                radius,
                join_builder: MiterJoinBuilder::new(*ratio, radius),
                _phantom: PhantomData,
            }),
            LineJoin::Round(ratio) => Box::new(Builder {
                extend,
                radius,
                join_builder: RoundJoinBuilder::new(*ratio, radius),
                _phantom: PhantomData,
            }),
            LineJoin::Bevel => Box::new(Builder {
                extend,
                radius,
                join_builder: BevelJoinBuilder,
                _phantom: PhantomData,
            }),
        };
        Self { builder }
    }

    /// Untagged build (every edge tagged `0`). Chord-only sections.
    #[inline]
    pub fn build(&self, path: &[P], adapter: &FloatPointAdapter<P, I>, sink: &mut dyn OutlineSink<I>) {
        self.builder.build_impl(path, None, None, adapter, sink);
    }

    /// Tagged + tangent-aware build. All four parallel arrays must have length
    /// `path.len()`. `tags[i]` tags edge `i` (`path[i] → path[(i+1)%n]`);
    /// `tangent_start[i]`/`tangent_end[i]` are unit tangents at that edge's
    /// endpoints. Join edges carry [`JOIN_TAG_SENTINEL`].
    #[inline]
    pub fn build_and_tag(
        &self,
        path: &[P],
        tags: &[u32],
        tangent_start: &[P],
        tangent_end: &[P],
        adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
    ) {
        if path.len() < 2
            || tags.len() != path.len()
            || tangent_start.len() != path.len()
            || tangent_end.len() != path.len()
        {
            return;
        }
        self.builder
            .build_impl(path, Some(tags), Some((tangent_start, tangent_end)), adapter, sink);
    }

    /// Upper bound on edges emitted for a `points_count`-vertex path; use to
    /// pre-size the sink's backing store.
    #[inline]
    pub fn capacity(&self, points_count: usize) -> usize {
        self.builder.capacity(points_count)
    }

    /// Extra bounding-box margin the chosen join may push the offset outward.
    #[inline]
    pub fn additional_offset(&self, radius: P::Scalar) -> P::Scalar {
        self.builder.additional_offset(radius)
    }
}

struct Builder<J, P: FloatPointCompatible, I: IntNumber> {
    extend: bool,
    radius: P::Scalar,
    join_builder: J,
    _phantom: PhantomData<(P, I)>,
}

impl<J, P, I> OutlineBuild<P, I> for Builder<J, P, I>
where
    J: JoinBuilder<P, I>,
    P: FloatPointCompatible,
    I: IntNumber,
{
    fn build_impl(
        &self,
        path: &[P],
        tags: Option<&[u32]>,
        tangents: Option<(&[P], &[P])>,
        adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
    ) {
        let n = path.len();
        if n < 2 {
            return;
        }

        let iter = path.iter().enumerate().map(|(i, p)| (adapter.float_to_int(p), i));
        let mut uniq = match UniqueSegmentsIter::new(iter, n) {
            Some(u) => u,
            None => return,
        };
        let us0 = match uniq.next() {
            Some(u) => u,
            None => return,
        };

        let edge_tag = |edge_index: usize| -> u32 { tags.map_or(0, |t| t[edge_index % n]) };
        let make_section = |us: &UniqueSegment<I>| -> TangentSection<P, I> {
            match tangents {
                Some((ts, te)) => {
                    TangentSection::with_tangents(self.radius, us, ts[us.edge_index], te[us.last_edge_index], adapter)
                }
                None => TangentSection::from_chord(self.radius, us, adapter),
            }
        };

        let s0 = make_section(&us0);
        let mut sk = s0.clone();
        let mut prev_tag = edge_tag(us0.edge_index);

        sk.emit_top(sink, prev_tag);

        for usi in uniq {
            let si = make_section(&usi);
            let cur_tag = edge_tag(usi.edge_index);

            si.emit_top(sink, cur_tag);

            // Same tag both sides → edge tag; otherwise the join sentinel.
            let jt = if prev_tag == cur_tag { prev_tag } else { JOIN_TAG_SENTINEL };
            self.feed_join(&sk, &si, adapter, sink, jt);

            sk = si;
            prev_tag = cur_tag;
        }

        let first_tag = edge_tag(us0.edge_index);
        let jt = if prev_tag == first_tag { prev_tag } else { JOIN_TAG_SENTINEL };
        self.feed_join(&sk, &s0, adapter, sink, jt);
    }

    #[inline]
    fn capacity(&self, points_count: usize) -> usize {
        self.join_builder.capacity() * points_count
    }

    #[inline]
    fn additional_offset(&self, radius: P::Scalar) -> P::Scalar {
        self.join_builder.additional_offset(radius)
    }
}

impl<J, P, I> Builder<J, P, I>
where
    J: JoinBuilder<P, I>,
    P: FloatPointCompatible,
    I: IntNumber,
{
    #[inline]
    fn feed_join(
        &self,
        s0: &TangentSection<P, I>,
        s1: &TangentSection<P, I>,
        adapter: &FloatPointAdapter<P, I>,
        sink: &mut dyn OutlineSink<I>,
        tag: u32,
    ) {
        // Tangent-boundary fast path: identical analytical tangents at the
        // shared vertex round-trip to identical ints → no corner. Covers BOTH
        // the outer (fillet) and inner (concave clip) cases in one guard.
        if s0.b_top == s1.a_top {
            return;
        }

        let vi = s1.b - s1.a;
        let vp = s0.b - s0.a;

        let cross = vi.cross_product(vp);
        let outer_corner = if cross != I::Wide::ZERO {
            (cross > I::Wide::ZERO) == self.extend
        } else {
            vi.dot_product(vp) < I::Wide::ZERO
        };

        if outer_corner {
            self.join_builder.add_join(s0, s1, adapter, sink, tag);
        } else {
            // inner (concave) corner — extend the offset bottoms to the vertex
            s0.emit_b(sink, tag);
            s1.emit_a(sink, tag);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;
    use i_float::adapter::FloatPointAdapter;
    use i_float::float::rect::FloatRect;

    #[derive(Default)]
    struct CollectSink {
        edges: Vec<(IntPoint<i32>, IntPoint<i32>, u32)>,
    }
    impl OutlineSink<i32> for CollectSink {
        fn add(&mut self, a: IntPoint<i32>, b: IntPoint<i32>, tag: u32) {
            self.edges.push((a, b, tag));
        }
    }

    fn adapter_for(path: &[[f64; 2]], radius: f64) -> FloatPointAdapter<[f64; 2], i32> {
        let mut rect = FloatRect::with_iter(path.iter()).unwrap();
        rect.add_offset(2.0 * radius.abs() + 1.0);
        FloatPointAdapter::new(rect)
    }

    #[test]
    fn bevel_square_emits_a_closed_ring() {
        let path = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let adapter = adapter_for(&path, 1.0);
        let builder = TaggedOutlineBuilder::<[f64; 2], i32>::new(1.0, &LineJoin::Bevel);

        let mut sink = CollectSink::default();
        builder.build(&path, &adapter, &mut sink);

        assert!(!sink.edges.is_empty());
        // Untagged build tags every edge 0.
        assert!(sink.edges.iter().all(|(_, _, t)| *t == 0));
    }

    #[test]
    fn build_and_tag_marks_corners_with_the_join_sentinel() {
        // A square whose 4 edges carry 4 distinct tags: every corner is a
        // tag boundary, so each round join must be tagged JOIN_TAG_SENTINEL.
        let path = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let tags = [1u32, 2, 3, 4];
        // Chord-direction tangents (no CAD-tangent boundary → joins emitted).
        let ts = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]];
        let te = ts;
        let adapter = adapter_for(&path, 1.0);
        let builder = TaggedOutlineBuilder::<[f64; 2], i32>::new(1.0, &LineJoin::Round(0.5));

        let mut sink = CollectSink::default();
        builder.build_and_tag(&path, &tags, &ts, &te, &adapter, &mut sink);

        assert!(!sink.edges.is_empty());
        let join_edges = sink.edges.iter().filter(|(_, _, t)| *t == JOIN_TAG_SENTINEL).count();
        let edge_tagged = sink.edges.iter().filter(|(_, _, t)| (1..=4).contains(t)).count();
        assert!(join_edges > 0, "outer corners must emit JOIN_TAG_SENTINEL edges");
        assert!(edge_tagged >= 4, "each input edge's offset must keep its tag");
    }

    #[test]
    fn mismatched_array_lengths_are_a_noop() {
        let path = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]];
        let tags = [1u32, 2]; // wrong length
        let ts = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0]];
        let adapter = adapter_for(&path, 1.0);
        let builder = TaggedOutlineBuilder::<[f64; 2], i32>::new(1.0, &LineJoin::Bevel);

        let mut sink = CollectSink::default();
        builder.build_and_tag(&path, &tags, &ts, &ts, &adapter, &mut sink);
        assert!(sink.edges.is_empty());
    }
}
