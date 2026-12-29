// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ssi/src/patches/bspline_coincide.rs::check and
// solidcore-kernel/src/surface/bspline_coincide::certify_bspline_coincidence_exact.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        // A complete chart or one of its knot cells can be the other chart after an
        // axis exchange, reversals and affine rescaling. Keep the regular search for
        // other overlaps, including partial overlaps of two larger rectangles.
        internal static SplineSurfaceIntersection? ReadExactOverlap(BSplineSurface a, BSplineSurface b,
            double tolerance, CancellationToken cancellationToken)
        {
            var swapped = a.ControlPoints.Length < b.ControlPoints.Length;
            var (parent, child) = swapped ? (b, a) : (a, b);
            var cell = parent.ControlPoints.Length != child.ControlPoints.Length;
            // Bound the chart search and the injectivity check before any extraction.
            if (parent.DegreeU is < 2 or > 3 || parent.DegreeV is < 2 or > 3 ||
                !parent.Weights.IsEmpty || !child.Weights.IsEmpty || parent.ControlPoints.Length > 1024 ||
                parent.ControlPoints.Length == (parent.DegreeU + 1) * (parent.DegreeV + 1) ||
                (parent.DegreeU, parent.DegreeV) != (child.DegreeU, child.DegreeV) &&
                (parent.DegreeU, parent.DegreeV) != (child.DegreeV, child.DegreeU) ||
                cell && child.ControlPoints.Length != (child.DegreeU + 1) * (child.DegreeV + 1))
                return null;
            var box = parent.GetControlNetBounds();
            var other = child.GetControlNetBounds();
            if (!box.Contains(other.Min) || !box.Contains(other.Max))
                return null;

            var cover = parent.CoverCoincidentSurface(child, tolerance, allowWrappedSeams: false,
                cancellationToken: cancellationToken);
            if (cover.Status != CoincidentSurfaceCoverStatus.Covered || !ReferenceEquals(cover.Surface, parent) ||
                cover.OtherMap is not { IsAffine: true } map || cover.HasRoundedPeriodEndpoints)
                return null;
            var domain = parent.ActiveSurfaceBounds;
            var window = map.TargetDomain;
            if (!domain.Contains(window.Min) || !domain.Contains(window.Max))
                return null;

            // The cover supplies a candidate map. Proximity alone, even far below the
            // caller's tolerance, cannot certify a RegionBoundary. An extracted cell
            // needs its own exact comparison because interval extraction widens its bound.
            var restricted = parent;
            if (cell)
            {
                var aligned = map.SwapAxes ? child.SwapUV() : child;
                if (map.ReverseU)
                    aligned = aligned.ReverseU();
                if (map.ReverseV)
                    aligned = aligned.ReverseV();
                if (!ExactBezierCell(parent, window, aligned, cancellationToken))
                    return null;
                restricted = parent.Extract(window);
                if (!restricted.ControlPoints.SequenceEqual(aligned.ControlPoints))
                    return null;
            }
            else if (window != domain || cover.MaximumGap != 0)
                return null;

            // A fold in the parent could bring another sheet through the child.
            // Certify the whole graph before discarding any of the outer spans.
            cancellationToken.ThrowIfCancellationRequested();
            if (!CertifyInjectiveProjection(parent, domain, new(0, 0, 1)) &&
                !CertifyInjectiveProjection(parent, domain, new(0, 1, 0)) &&
                !CertifyInjectiveProjection(parent, domain, new(1, 0, 0)))
                return null;

            var (left, right) = swapped ? (child, restricted) : (restricted, child);
            var pair = new SplinePairSection(left, left.ActiveSurfaceBounds, right, right.ActiveSurfaceBounds,
                tolerance, useTrimBoundaries: false);
            if (!pair.TryIntersectMatchedProjection() ||
                pair._curves is not [{ Kind: SplineSectionKind.CoincidentBoundary } rim] ||
                pair._points.Count != 0 || pair._overlaps.Count == 0)
                return null;
            return new([rim], [], [.. pair._overlaps], [], null);
        }

        private static bool ExactBezierCell(BSplineSurface parent, Bounds2d box, BSplineSurface child,
            CancellationToken cancellationToken)
        {
            var p = parent.DegreeU;
            var q = parent.DegreeV;
            var u = SplineBasis.FindSpan(parent.KnotsU, p, box.Min.X);
            var v = SplineBasis.FindSpan(parent.KnotsV, q, box.Min.Y);
            if (child.DegreeU != p || child.DegreeV != q ||
                parent.KnotsU[u] != box.Min.X || parent.KnotsU[u + 1] != box.Max.X ||
                parent.KnotsV[v] != box.Min.Y || parent.KnotsV[v + 1] != box.Max.Y)
                return false;

            // The i-th Bernstein pole is the blossom with p-i lower and i upper
            // knots. Apply it to each column, then to the resulting row.
            Span<Point3d> row = stackalloc Point3d[q + 1];
            var stride = parent.ControlPointCountV;
            for (var i = 0; i <= p; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                for (var k = 0; k <= q; k++)
                {
                    var index = (u - p) * stride + v - q + k;
                    if (!Blossom(parent.ControlPoints[index..], stride, parent.KnotsU, u, p, i, out row[k]))
                        return false;
                }
                for (var j = 0; j <= q; j++)
                    if (!Blossom(row, 1, parent.KnotsV, v, q, j, out var point) ||
                        point != child.ControlPoints[i * (q + 1) + j])
                        return false;
            }
            return true;

            static bool Blossom(ReadOnlySpan<Point3d> poles, int stride, ReadOnlySpan<double> knots, int span,
                int degree, int upper, out Point3d pole)
            {
                pole = default;
                Span<Point3d> work = stackalloc Point3d[degree + 1];
                for (var i = 0; i <= degree; i++)
                    work[i] = poles[i * stride];
                for (var r = 1; r <= degree; r++)
                {
                    var t = r <= degree - upper ? knots[span] : knots[span + 1];
                    for (var j = degree; j >= r; j--)
                    {
                        var lo = knots[span - degree + j];
                        var hi = knots[span + j - r + 1];
                        var a = work[j - 1];
                        var b = work[j];
                        if (t == hi || a == b)
                            continue;
                        if (t == lo)
                        {
                            work[j] = a;
                            continue;
                        }
                        var fraction = (t - lo) / (hi - lo);
                        var c = a.Along(b.OffsetFrom(a), fraction);
                        // The dyadic shortcut is valid only if every intermediate
                        // coordinate is exact. Compare the products as integers.
                        if (!c.IsFinite ||
                            !ExactVectorAlignment.HaveSameAffineParameter(t, lo, hi, c.X, a.X, b.X) ||
                            !ExactVectorAlignment.HaveSameAffineParameter(t, lo, hi, c.Y, a.Y, b.Y) ||
                            !ExactVectorAlignment.HaveSameAffineParameter(t, lo, hi, c.Z, a.Z, b.Z))
                            return false;
                        work[j] = c;
                    }
                }
                pole = work[degree];
                return true;
            }
        }
    }

    private static SplineTraceIntersection? TraceBoundedOverlap(BSplineSurface first, BSplineSurface second,
        SplineSurfaceIntersection overlap, double tolerance, CancellationToken cancellationToken)
    {
        var rim = overlap.Curves[0];
        var knots = rim.Curve.Knots;
        var worst = 0d;
        // Report the sampled gap on the original charts, just as the Hermite fitter does.
        for (var i = 1; i < knots.Length; i++)
        {
            if (knots[i] == knots[i - 1])
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = 0; j <= 4; j++)
            {
                var t = double.Lerp(knots[i - 1], knots[i], j / 4d);
                var point = rim.Curve.Evaluate(t);
                Measure(first, rim.FirstParameters.Evaluate(t), point);
                Measure(second, rim.SecondParameters.Evaluate(t), point);
                if (!(worst <= tolerance))
                    return null;
            }
        }
        var trace = new FittedSplineIntersectionTrace(rim.Curve, rim.FirstParameters, rim.SecondParameters, true, worst)
            { IsCoincidentBoundary = true };
        return new([trace], [], []);

        void Measure(BSplineSurface surface, Point3d uv, Point3d point)
        {
            var p = surface.ActiveSurfaceBounds.Clamp(new(uv.X, uv.Y));
            worst = Math.Max(worst, surface.Evaluate(p.X, p.Y).OffsetFrom(point).Length);
        }
    }
}
