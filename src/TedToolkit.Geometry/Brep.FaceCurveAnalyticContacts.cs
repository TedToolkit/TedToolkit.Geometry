// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spatial contact path in solidcore-kernel/src/intersect/curve_class/p9.rs
// and curve/ellipse/p2.rs::intersect_with_line at 374713f0. The interval tests follow
// intersect/curve_class/p3.rs::{classify_edge_interval, ends_on_edge, curve_runs_along}.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // An authored UV curve never enters the spatial analytic cache. Limit the spatial tests
    // to a single touch or one excursion across the same bounded straight edge.
    private (double? MergedParameter, BrepEdgeId Edge)? ReadSpatialArcContact(PlanarSurface3d plane, BSplineCurve source,
        ReadOnlySpan<BrepFaceCurveInterval> parts, double tolerance, CancellationToken cancellationToken)
    {
        if (parts.Length is not (2 or 3) || !(tolerance > 0) || source.Degree != 2 || source.ControlPoints.Length != 3 ||
            source.Weights.IsEmpty || parts[0].Start.Parameter != source.DomainStart || parts[^1].End.Parameter != source.DomainEnd ||
            parts[0].Start.Classification.Location != BrepFacePointLocation.Interior ||
            parts[0].Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
            parts.Length == 3 && parts[1].Midpoint.Classification.Location != BrepFacePointLocation.Outside ||
            parts[^1].Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
            parts[^1].End.Classification.Location != BrepFacePointLocation.Interior ||
            parts[0].End.Classification.Edge is not { } id || parts[1].Start.Classification.Edge != id ||
            parts[^2].End.Classification.Edge != id || parts[^1].Start.Classification.Edge != id)
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        var edge = GetEdge(id);
        if (edge.Curve is not (LineSegment3d or Line3d) || !edge.Interval.IsBounded ||
            edge.StartVertex is null || edge.EndVertex is null || edge.StartVertex == edge.EndVertex ||
            !source.TryGetAnalyticGeometry(out var geometry) || geometry is not CircularArc3d arc)
            return null;

        var start = edge.Curve.Evaluate(edge.Interval.Min);
        var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        var span = end.OffsetFrom(start);
        if (!span.TryGetLengthAndDirection(out var length, out var axis) || !double.IsFinite(length) ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return null;

        // The analytic cache verifies circular conic coefficients and traversal. Also require
        // the whole positive-weight control hull and line to share the affine support.
        var circle = arc.Circle;
        // A tilted line needs refinement in intersect_with_line. Its projected chord
        // cannot establish a touch even when the control net fits inside the plane band.
        if (Math.Abs(axis.Dot(circle.Frame.ZAxis)) > Math.Sqrt(Line3d.EffectiveZero))
            return null;
        var zero = Line3d.EffectiveZero * (1 + Math.Max(circle.Center.MaximumMagnitude, circle.Radius));
        if (!(zero < DefaultTolerance && OnPlane(start) && OnPlane(end) && OnPlane(circle.Center)))
            return null;
        foreach (var point in source.ControlPoints)
            if (!OnPlane(point))
                return null;

        // geom/geom_utility/p1.rs::line_coplanar_circle_intersect_distinct and
        // geom/tol.rs::within_contact_tol use the system zone independently of projection tolerance.
        var along = circle.Center.OffsetFrom(start).Dot(axis);
        var foot = start.Along(axis, along);
        var distance = foot.OffsetFrom(circle.Center).Length;
        var gap = circle.Radius - distance;
        var size = Math.Max(foot.MaximumMagnitude, circle.Center.MaximumMagnitude) + circle.Radius;
        var contact = DefaultTolerance + CertifiedGeometry.Gamma(32) * size;
        if (!(circle.Radius + distance > contact && (parts.Length == 2 ? Math.Abs(gap) <= contact : gap > 0)))
            return null;

        // curve_class/p9.rs::edge_solutions sums the source and ordinary edge zones for
        // the point solve. The system contact threshold above stays independent of both.
        var pointTolerance = edge.Tolerance + tolerance;
        // touch_at_an_end takes precedence if either bounded operand ends on this stretch.
        var reach = Math.Sqrt((circle.Radius + distance) * Math.Max(gap, 0)) + (DefaultTolerance + pointTolerance);
        var first = source.Evaluate(source.DomainStart).OffsetFrom(foot).Dot(axis);
        var last = source.Evaluate(source.DomainEnd, SplineKnotSide.Left).OffsetFrom(foot).Dot(axis);
        if (!(along > reach && length - along > reach && Math.Min(first, last) < -reach && Math.Max(first, last) > reach))
            return null;

        // Retain the original trim parameter(s) for a single contact or a distinct secant.
        if (parts.Length == 2 || gap > contact)
            return (null, id);
        if (edge.Tolerance != 0)
        {
            // A seam has its own reach. Only use the combined band on an unambiguous material boundary.
            var uses = GetRadialEdgeUses(id);
            if (uses.Length > 2 || uses is [var a, var b] && a.Face == b.Face)
                return null;
        }

        // Dropping the line foot onto the circle is a radial cut. Intersect the original spline
        // with that plane to keep its clock, even when the two crossings are asymmetric.
        try
        {
            var drops = source.IntersectPlane(new(foot, axis));
            if (drops is not [{ IsRange: false } drop] ||
                !(parts[1].Start.Parameter < drop.Parameters.Min && drop.Parameters.Min < parts[1].End.Parameter))
                return null;
            // intersect_with_line takes the scaled zero at the dropped point on the circle.
            var scaledZero = Line3d.EffectiveZero * (1 + drop.Point.MaximumMagnitude);
            if (!(drop.Point.OffsetFrom(foot).Length <= pointTolerance + scaledZero))
                return null;
            return (drop.Parameters.Min, id);
        }
        catch (ArithmeticException)
        {
            // The existing trim roots remain valid if the radial station cannot be isolated.
            return null;
        }

        bool OnPlane(Point3d point) => Math.Abs(point.OffsetFrom(plane.Origin).Dot(normal)) <= zero;
    }

    private void ClassifySpatialArcRuns(BSplineCurve source, Span<BrepFaceCurveInterval> intervals,
        BrepEdgeId id, double tolerance, CancellationToken cancellationToken)
    {
        var edge = GetEdge(id);
        // xsect_tol_3d_from_zones uses the two actual zones. An exact edge contributes zero.
        var band = tolerance + edge.Tolerance;
        if (!(band > 0 && double.IsFinite(band)) ||
            !CertifiedSplinePieceBounds.CanClip(source.Knots, source.Degree, new(source.DomainStart, source.DomainEnd)) ||
            !CertifiedCurveSegments.TryGetPoint(edge.Curve, edge.Interval.Min, SplineKnotSide.Right, out var lineStart) ||
            !CertifiedCurveSegments.TryGetPoint(edge.Curve, edge.Interval.Max, SplineKnotSide.Left, out var lineEnd))
            return;
        var first = edge.Curve.Evaluate(edge.Interval.Min);
        var last = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        if (!last.OffsetFrom(first).TryGetLengthAndDirection(out var length, out var axis) || !(length > band))
            return;
        var controls = CertifiedSplinePieceBounds.ReadControls(source.ControlPoints, source.Weights, out var scale);
        var classification = new BrepFaceUvClassification(BrepFacePointLocation.Edge, id);
        foreach (ref var part in intervals)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                if (CertifiesRun(part))
                    part = new(part.Start with { Classification = classification }, part.Midpoint with { Classification = classification },
                        part.End with { Classification = classification });
            }
            catch (ArithmeticException)
            {
                // Keep the original trim classification if the enclosure cannot be evaluated.
            }
        }

        bool CertifiesRun(BrepFaceCurveInterval part)
        {
            var start = source.Evaluate(part.Start.Parameter);
            var end = source.Evaluate(part.End.Parameter, SplineKnotSide.Left);
            var s0 = Along(start);
            var s1 = Along(end);
            if (!(0 < s0 && s0 < 1 && 0 < s1 && s1 < 1 && s0 != s1 && end.OffsetFrom(start).Length > band))
                return false;

            // A free end needs a drop clear of both vertices, two tangent directions and
            // one whole-piece enclosure before it can be promoted to the edge.
            var bothMatched = part.Start.Classification.Edge == id && part.End.Classification.Edge == id;
            if (!bothMatched)
            {
                var free = part.Start.Classification.Edge is null ? start : end;
                if (!(free.OffsetFrom(GetVertex(edge.StartVertex!.Value).Point).Length > band &&
                    free.OffsetFrom(GetVertex(edge.EndVertex!.Value).Point).Length > band &&
                    Parallel(part.Start) && Parallel(part.End)))
                    return false;
            }
            return RunsAlong(part.Parameters, s0, s1, bothMatched);
        }

        double Along(Point3d point) => point.OffsetFrom(first).Dot(axis) / length;

        bool Parallel(BrepFaceCurveStation station)
        {
            var tangent = source.EvaluateJet(station.Parameter, station.Side).FirstDerivative;
            if (!tangent.TryGetLengthAndDirection(out var speed, out var unit) || !(speed > Line3d.EffectiveZero))
                return false;
            var angle = unit.AngleTo(axis);
            return Math.Min(angle, Math.PI - angle) < .5 * Math.PI / 180;
        }

        bool RunsAlong(ParameterInterval range, double from, double to, bool bothMatched)
        {
            const int maxSplits = 1024; // p3.rs::RUN_ALONG_PIECES
            var pending = new Stack<(ParameterInterval Range, double From, double To)>();
            pending.Push((range, from, to));
            var splits = 0;
            while (pending.TryPop(out var pair))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (WithinBand(pair.Range, pair.From, pair.To))
                    continue;
                if (!bothMatched || ++splits > maxSplits)
                    return false;
                var middle = pair.Range.Midpoint;
                if (!(pair.Range.Min < middle && middle < pair.Range.Max))
                    return false;
                var dropped = Along(source.Evaluate(middle));
                if (!(Math.Min(pair.From, pair.To) < dropped && dropped < Math.Max(pair.From, pair.To)))
                    return false;
                pending.Push((new(middle, pair.Range.Max), dropped, pair.To));
                pending.Push((new(pair.Range.Min, middle), pair.From, dropped));
            }
            return true;
        }

        // pieces_apart_bound: the line segment is its own chord. The positive-weight
        // quadratic is enclosed by its three clipped controls. Its middle control's
        // distance to the chord bounds the deviation in both directions. Outward-rounded
        // controls include the clipping and projection errors at both ends.
        bool WithinBand(ParameterInterval range, double from, double to)
        {
            var net = CertifiedSplinePieceBounds.Clip(controls, source.Knots, source.Degree, 1, range);
            if (net.Length != 3 || !(net[0].Weight.Low > 0 && net[1].Weight.Low > 0 && net[2].Weight.Low > 0))
                return false;
            var a = net[0].Project() * scale;
            var q = net[1].Project() * scale;
            var b = net[2].Project() * scale;
            var chord = b - a;
            var projection = (q - a).Dot(chord) / chord.LengthSquared();
            if (!projection.IsFinite)
                return false;
            var fraction = Math.Clamp(double.Lerp(projection.Low, projection.High, .5), 0, 1);
            var rho = (q - (a + chord * fraction)).ScaledLength().High;
            var delta = lineEnd - lineStart;
            var gapA = (a - (lineStart + delta * from)).ScaledLength().High;
            var gapB = (b - (lineStart + delta * to)).ScaledLength().High;
            return (rho + Math.Max(gapA, gapB)) * (1 + CertifiedGeometry.Gamma(3)) < band;
        }
    }
}
