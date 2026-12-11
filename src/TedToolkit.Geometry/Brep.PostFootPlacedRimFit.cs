// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the interval reach and true placed support stops in separate_ends/corridor.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryMeasurePlacedPostFootRimFit(BrepVertexId corner, (BrepEdgeId Guide, PostFootRay Rim) first,
        (BrepEdgeId Guide, PostFootRay Rim) second, double requested, double clearance, double tolerance,
        CancellationToken token, out (double Radius, BrepEdgeId Edge) fit)
    {
        fit = default;
        if (!IsPlacedRim(first.Rim) || !IsPlacedRim(second.Rim) ||
            !ReadRim(first.Rim, out var a) || !ReadRim(second.Rim, out var b) || requested <= Math.Min(a.High, b.High))
            return false;

        // The ordinary two-arm operation reserves clearance for its initial stitch and
        // foreign boundaries. Leave that same clearance before the original rim stop.
        var firstStop = Math.Min(a.Low, first.Rim.Length);
        var secondStop = Math.Min(b.Low, second.Rim.Length);
        var usable = Math.BitDecrement(((RoundedInterval)Math.Min(firstStop, secondStop)).TightSubtract(clearance).Low);
        if (!(usable > tolerance && usable < requested && usable + clearance < Math.Min(first.Rim.Length, second.Rim.Length)))
            return false;
        var limiting = a.High < b.Low ? first.Guide : b.High < a.Low ? second.Guide :
            first.Guide.Index < second.Guide.Index ? first.Guide : second.Guide;
        fit = (usable, limiting);
        return true;

        static bool IsPlacedRim(PostFootRay rim) => rim.Direction is { Z: 0 } && rim.Direction.X != 0 && rim.Direction.Y != 0;

        bool ReadRim(PostFootRay rim, out RoundedInterval reach)
        {
            reach = default;
            token.ThrowIfCancellationRequested();
            var edge = GetEdge(rim.Id);
            var direction = new RoundedVector3d(rim.Direction);
            var length = direction.Length();
            var forward = edge.StartVertex == corner;
            var start = GetVertex(corner).Point;
            if (edge.Curve is not (Line3d or LineSegment3d) || !StopsAtRimEnd(rim, edge, direction) ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } spatial ||
                GetRadialEdgeUses(rim.Id) is not [var firstUse, var secondUse] || firstUse.Face == secondUse.Face ||
                !ReadReach(new(spatial.ControlPoints[0]), new(spatial.ControlPoints[1]), out var held) ||
                !ReadLift(firstUse, out var firstLift) || !ReadLift(secondUse, out var secondLift))
                return false;
            reach = new(Math.Min(held.Low, Math.Min(firstLift.Low, secondLift.Low)),
                Math.Min(held.High, Math.Min(firstLift.High, secondLift.High)));
            return reach.IsFinite && reach.Low > tolerance;

            bool ReadLift(BrepEdgeUseReference use, out RoundedInterval bound)
            {
                bound = default;
                var face = GetFace(use.Face);
                var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (face.Plane is not { } plane || face.ModeledDomain is not { } domain ||
                    trim.Edge != rim.Id || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } parameters ||
                    BrepCurveGeometry.ReadExactAffineSpline(parameters, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } curve)
                    return false;
                var a = curve.ControlPoints[0];
                var b = curve.ControlPoints[1];
                return domain.Contains(new Point2d(a.X, a.Y)) && domain.Contains(new Point2d(b.X, b.Y)) &&
                    ReadReach(Lift(a), Lift(b), out bound);

                RoundedVector3d Lift(Point3d uv) => new RoundedVector3d(plane.Origin) +
                    new RoundedVector3d(plane.AxisU) * uv.X + new RoundedVector3d(plane.AxisV) * uv.Y;
            }

            bool ReadReach(RoundedVector3d a, RoundedVector3d b, out RoundedInterval bound)
            {
                var origin = new RoundedVector3d(start);
                var near = ((forward ? a : b) - origin).Dot(direction).TightDivide(length);
                var far = ((forward ? b : a) - origin).Dot(direction).TightDivide(length);
                var span = far.TightSubtract(near);
                bound = new(Math.Min(far.Low, span.Low), Math.Min(far.High, span.High));
                return near.IsFinite && near.Magnitude <= tolerance && bound.IsFinite && bound.Low > tolerance;
            }
        }

        bool StopsAtRimEnd(PostFootRay rim, BrepEdge rail, RoundedVector3d direction)
        {
            var end = GetVertex(rim.End);
            var adjacent = Enumerable.Range(0, Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
            {
                var edge = GetEdge(id);
                return id != rim.Id && (edge.StartVertex == rim.End || edge.EndVertex == rim.End);
            }).ToArray();
            if (adjacent.Length != 2)
                return false;
            foreach (var id in adjacent)
            {
                token.ThrowIfCancellationRequested();
                var edge = GetEdge(id);
                if (edge.Curve is not (Line3d or LineSegment3d) || !TryReadPostFootRay(id, rim.End, tolerance, token, out var continuation))
                    return false;
                var other = GetVertex(continuation.End);
                var sine = direction.Cross(new(continuation.Direction)).Length().TightDivide(direction.Length())
                    .TightDivide(new RoundedVector3d(continuation.Direction).Length());
                var distance = (new RoundedVector3d(other.Point) - new RoundedVector3d(end.Point)).Length();
                var sideways = sine.TightMultiply(distance);
                var zone = ((RoundedInterval)end.Tolerance).TightAdd(rail.Tolerance).TightAdd(edge.Tolerance)
                    .TightAdd(other.Tolerance).TightMultiply(2);
                if (!sideways.IsFinite || sine.Low <= CertifiedGeometry.Gamma(64) || sideways.Low <= Math.Max(zone.High, clearance))
                    return false;
            }
            return true;
        }
    }
}
