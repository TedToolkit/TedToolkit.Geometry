// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve/curve/p9.rs::add_perpendicular_points with interval bounds on p4.rs::PerpendicularToVector.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static partial class CurveDirectionalEnds
{
    // An extremum must be at a boundary or where C'(t) . axis = 0. Search the entire
    // trimmed span, including its joins, without accepting a finite sampling as a proof.
    private static void AddProceduralEnds(ICurve3d curve, ParameterInterval range, Vector3d axis,
        Action<Point3d> include, CancellationToken token)
    {
        var breaks = new SortedSet<double> { range.Min, range.Max };
        switch (curve)
        {
            case CurveOnSurface trace when HasConnectedSupport(trace, range):
                foreach (var site in trace.GetBreaks(range))
                    breaks.Add(site.Parameter);
                break;
            case ProjectedCurve3d projection when SupportsSource(projection.SourceCurve):
                foreach (var (knot, _) in projection.GetSourceKnots(range))
                    breaks.Add(knot);
                break;
            case OffsetCurve3d offset when SupportsSource(offset.SourceCurve):
                // The displayed knot clock is reflected on reversal, including after a trim.
                foreach (var knot in offset.GetKnots(range))
                    breaks.Add(knot);
                break;
            default:
                throw new NotSupportedException("No tangent enclosure is available for this procedural trim.");
        }

        var normal = new RoundedVector3d(axis);
        var nodes = 0;
        var left = range.Min;
        foreach (var right in breaks)
        {
            token.ThrowIfCancellationRequested();
            if (right <= left)
                continue;
            // At a C0 carrier join an offset can jump even when the carrier is continuous.
            // The left-hand point is already present, so retain the right limit as well.
            include(curve.Evaluate(left, SplineKnotSide.Right));
            if (right < range.Max)
                include(Evaluate(curve, right));
            Search(left, right, 0);
            left = right;
        }

        bool SupportsSource(ICurve3d source)
        {
            if (source is BSplineCurve)
                return true;
            if (source is not HomogeneousBSplineCurve rational)
                return false;

            // Require the same positive carrier weights as the direct directional spline solve.
            foreach (var pole in rational.ControlPoints)
            {
                token.ThrowIfCancellationRequested();
                if (!(pole.Weight > 0))
                    throw new ArithmeticException("The procedural source has a nonpositive spline weight.");
            }
            return true;
        }

        void Search(double lo, double hi, int depth)
        {
            if (++nodes % CancellationPoll == 0)
                token.ThrowIfCancellationRequested();
            if (nodes > MaximumNodes || depth > MaximumDepth)
                throw new ArithmeticException("The perpendicular tangent search exceeded its isolation budget.");
            var middle = .5 * lo + .5 * hi;
            var resolved = TryReadTangent(curve, new(lo, hi), out var tangent);
            if (resolved)
            {
                var rate = tangent.Dot(normal);
                if (!rate.IsFinite)
                    throw new ArithmeticException("A procedural projection derivative is nonfinite.");
                if (rate.Low > 0 || rate.High < 0 || rate == default)
                    return;
                // The projected variation on the retained interval is bounded by width times
                // the largest possible projected speed. Endpoints remain the first witnesses on a tie.
                var scale = (range.Max - range.Min) * tangent.ScaledLength().Magnitude;
                if (double.IsFinite(scale) && rate.Magnitude * (hi - lo) <= Epsilon * scale)
                {
                    include(Evaluate(curve, middle));
                    return;
                }
            }
            if (!(lo < middle && middle < hi))
            {
                if (!resolved)
                    throw new ArithmeticException("A procedural trim has an unresolved or singular tangent.");
                include(Evaluate(curve, lo));
                include(Evaluate(curve, hi));
                return;
            }
            if (resolved)
                include(Evaluate(curve, middle));
            Search(lo, middle, depth + 1);
            Search(middle, hi, depth + 1);
        }
    }

    // A full-multiplicity knot can separate two unrelated sheets. The chain rule
    // applies on this edge if its bounded UV image is strictly clear of every such cut.
    private static bool HasConnectedSupport(CurveOnSurface trace, ParameterInterval range)
    {
        var sheet = trace.Surface;
        if (!sheet.HasInteriorBreaks)
            return true;
        if (!CurveGapQueries.TryEncloseCurve(trace.ParameterCurve, range, out var uv))
            return false;

        var u = uv.X;
        var v = uv.Y;
        if (!trace.UsesStoredUv)
        {
            var chart = trace.SurfaceDomain;
            u = new(chart.U.Clamp(u.Low), chart.U.Clamp(u.High));
            v = new(chart.V.Clamp(v.Low), chart.V.Clamp(v.High));
        }
        return ClearOfCuts(sheet.KnotsU, sheet.DegreeU, u) && ClearOfCuts(sheet.KnotsV, sheet.DegreeV, v);

        static bool ClearOfCuts(ReadOnlySpan<double> knots, int degree, Interval active)
        {
            var end = knots.Length - degree - 1;
            for (var i = degree + 1; i < end - degree; i++)
            {
                var knot = knots[i];
                if (knots[degree] < knot && knot < knots[end] && knot == knots[i + degree] &&
                    active.Low <= knot && knot <= active.High)
                    return false;
            }
            return true;
        }
    }

    private static bool TryReadTangent(ICurve3d curve, Interval t, out RoundedVector3d tangent)
    {
        tangent = default;
        if (curve is CurveOnSurface trace)
        {
            if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(trace.ParameterCurve, t, 1, out var uv))
                return false;
            // Stored UV is the actual surface clock. Its rectangle is metadata only.
            // Other traces clamp to the authored chart, even when that chart extends past the net.
            var (u, du) = trace.UsesStoredUv ? (uv.Position.X, uv.First.X) :
                Clip(uv.Position.X, uv.First.X, trace.SurfaceDomain.U);
            var (v, dv) = trace.UsesStoredUv ? (uv.Position.Y, uv.First.Y) :
                Clip(uv.Position.Y, uv.First.Y, trace.SurfaceDomain.V);
            if (trace.UsesStoredUv || trace.ContinuesEndSpans)
            {
                if (!SurfaceCertification.TryEncloseChartJet(trace.Surface, u, v, SurfaceCertification.ChartJet.PartialU, out var pu) ||
                    !SurfaceCertification.TryEncloseChartJet(trace.Surface, u, v, SurfaceCertification.ChartJet.PartialV, out var pv))
                    return false;
                tangent = pu * du + pv * dv;
            }
            else
            {
                if (!SurfaceCertification.TryReadGapSurfaceJet(trace.Surface, u, v, 1, out var sheet, useDifferenceNets: true))
                    return false;
                tangent = sheet.U * du + sheet.V * dv;
            }
            return tangent.IsFinite;
        }

        if (curve is ProjectedCurve3d projection &&
            SurfaceCertification.TryReadGapCurveJet(projection.SourceCurve, t, 1, SplineKnotSide.Right, out var source))
        {
            // Project both members of the homogeneous first jet before differentiating X/W.
            var p = projection.ProjectControl(new(source.Position.X, source.Position.Y, source.Position.Z, 1));
            var d = projection.ProjectControl(new(source.First.X, source.First.Y, source.First.Z, 0));
            var position = new RoundedVector3d(p.X, p.Y, p.Z) / p.Weight;
            tangent = (new RoundedVector3d(d.X, d.Y, d.Z) - position * d.Weight) / p.Weight;
            return position.IsFinite && tangent.IsFinite;
        }

        if (curve is OffsetCurve3d offset)
        {
            // Zero crossings of the projected derivative are invariant under the offset's
            // nonzero affine parameter scale. Keep the normal and distance on the source side.
            var active = offset.SourceInterval == offset.Domain && !offset.IsReversed
                ? new ParameterInterval(t.Low, t.High)
                : offset.Trim(new(t.Low, t.High)).SourceInterval;
            if (!SurfaceCertification.TryReadGapCurveJet(offset.SourceCurve, new(active.Min, active.Max), 2,
                    SplineKnotSide.Right, out var basis))
                return false;
            tangent = basis.First;
            if (offset.Distance == 0)
                return true;
            // Differentiate (C' x n) / |C' x n| only where the entire span is regular.
            var normal = new RoundedVector3d(offset.Normal);
            var cross = basis.First.Cross(normal);
            var speed = cross.ScaledLength();
            if (!(speed.Low > 0 && speed.IsFinite))
                return false;
            var unit = cross / speed;
            var change = basis.Second.Cross(normal);
            tangent += (change - unit * change.Dot(unit)) * (offset.Distance / speed);
            return tangent.IsFinite;
        }
        return false;

        static (Interval Coordinate, Interval Rate) Clip(Interval position, Interval rate, ParameterInterval bounds)
        {
            var clipped = new Interval(bounds.Clamp(position.Low), bounds.Clamp(position.High));
            if (position.High <= bounds.Min || position.Low >= bounds.Max)
                return (clipped, default);
            if (position.Low < bounds.Min || position.High > bounds.Max)
                rate = new(Math.Min(0, rate.Low), Math.Max(0, rate.High));
            return (clipped, rate);
        }
    }
}
