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
            if (source is BSplineCurve or Line3d or LineSegment3d or HermiteCurve3d || ConicCurve2d.Supports(source))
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
                    include(Evaluate(curve, Station(lo, middle, hi)));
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
            // A parent midpoint can round to the extreme projection well before its
            // transverse coordinates have converged. Visit the isolated stations first.
            Search(lo, middle, depth + 1);
            Search(middle, hi, depth + 1);
            if (resolved)
                include(Evaluate(curve, middle));
        }

        double Station(double lo, double middle, double hi)
        {
            // As for a spline turning range, interpolate the projected tangent only inside
            // the accepted enclosure. Use one-sided spans so a trim never has zero width
            // and neither probe crosses a join or a reflected offset knot.
            if (!(lo < middle && middle < hi) ||
                !TryReadTangent(curve, new(lo, Math.BitIncrement(lo)), out var leftTangent) ||
                !TryReadTangent(curve, new(Math.BitDecrement(hi), hi), out var rightTangent))
                return middle;
            var start = leftTangent.Dot(normal);
            var end = rightTangent.Dot(normal);
            if (!(start.IsFinite && end.IsFinite))
                return middle;
            var a = .5 * start.Low + .5 * start.High;
            var b = .5 * end.Low + .5 * end.High;
            if (end.Low <= 0 && end.High >= 0 && (start.Low > 0 || start.High < 0))
                return hi;
            if (start.Low <= 0 && start.High >= 0 && (end.Low > 0 || end.High < 0))
                return lo;
            return Math.Sign(a) != Math.Sign(b) && double.IsFinite(a - b)
                ? double.Lerp(lo, hi, a / (a - b))
                : middle;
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

    private static bool TryReadSourceJet(ICurve3d source, Interval t, int order,
        out SurfaceCertification.GapCurveJet jet)
    {
        if (source is BSplineCurve or HomogeneousBSplineCurve)
            return SurfaceCertification.TryReadGapCurveJet(source, t, order, SplineKnotSide.Right, out jet);

        jet = default;
        if (source is Line3d line)
        {
            var direction = new RoundedVector3d(line.Direction);
            jet = new(new RoundedVector3d(line.Origin) + direction * t, direction, default);
        }
        else if (source is LineSegment3d segment)
        {
            var start = new RoundedVector3d(segment.Start);
            var direction = new RoundedVector3d(segment.End) - start;
            jet = new(start + direction * t, direction, default);
        }
        else if (source is HermiteCurve3d hermite)
        {
            // Form the power coefficients from the displacement so a translation never enters the tangent.
            var start = new RoundedVector3d(hermite.Start);
            var delta = new RoundedVector3d(hermite.End) - start;
            var first = new RoundedVector3d(hermite.StartDerivative);
            var last = new RoundedVector3d(hermite.EndDerivative);
            var quadratic = delta * 3 - first * 2 - last;
            var cubic = first + last - delta * 2;
            jet = new(start + ((cubic * t + quadratic) * t + first) * t,
                (cubic * 3 * t + quadratic * 2) * t + first, cubic * 6 * t + quadratic * 2);
        }
        else
        {
            var span = CurveTaylorSpan.ReadLiftCurve(source, new(t.Low, t.High), default);
            if (span.Length != 1 || !span[0].TryRead(t.Low, t.High, out var value))
                return false;
            // The Taylor series stores the coefficient of h², half the second derivative.
            jet = new(new(value.X[0], value.Y[0], value.Z[0]), new(value.X[1], value.Y[1], value.Z[1]),
                new(value.X[2] * 2, value.Y[2] * 2, value.Z[2] * 2));
        }
        return jet.Position.IsFinite && jet.First.IsFinite && jet.Second.IsFinite;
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
            TryReadSourceJet(projection.SourceCurve, t, 1, out var source))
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
            if (!TryReadSourceJet(offset.SourceCurve, new(active.Min, active.Max), 2, out var basis))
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
