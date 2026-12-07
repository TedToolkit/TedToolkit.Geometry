// Adapts the tangent-end continuation of SolidCore's blend/fillet_geom/tangent_end_rib.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryFitTangentConicalRound(Brep body, BrepVertexId vertex, Vector3d along, ConeSurface3d cone,
        BSplineSurface cap, BSplineSurface round, BrepEdgeUse first, BrepEdgeUse second, Bounds2d window, double tolerance,
        [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section)
    {
        section = null;
        var axis = cone.Frame.ZAxis;
        var origin = cone.Frame.Origin;
        var corner = body.GetVertex(vertex).Point;
        if (Math.Abs(axis.Dot(along)) > AngularRoundoff || !axis.Cross(along).TryNormalizeDirection(out var radial) ||
            !TryReadOpenIsoTrim(cap, first.ParameterCurve, out var a, out var b) ||
            !TryReadOpenIsoTrim(cap, second.ParameterCurve, out var c, out var d))
            return false;
        if (corner.OffsetFrom(origin).Dot(radial) < 0)
            radial = radial.Scale(-1);

        var firstFar = FarVertex(first);
        var secondFar = FarVertex(second);
        var firstIsLevel = Math.Abs(firstFar.OffsetFrom(corner).Dot(axis)) <= tolerance / 8;
        if (firstIsLevel == (Math.Abs(secondFar.OffsetFrom(corner).Dot(axis)) <= tolerance / 8))
            return false;
        if (body.GetEdge(first.Edge).EndVertex == vertex)
            (a, b) = (b, a);
        if (body.GetEdge(second.Edge).EndVertex == vertex)
            (c, d) = (d, c);
        var (rim, farRim, seam, farSeam) = firstIsLevel ? (a, b, c, d) : (c, d, a, b);
        var angularU = rim.Y == farRim.Y;
        if (angularU ? seam.X != farSeam.X : seam.Y != farSeam.Y)
            return false;
        var seamAngle = angularU ? seam.X : seam.Y;
        var farAngle = angularU ? farRim.X : farRim.Y;
        var rimHeight = angularU ? rim.Y : rim.X;
        var farHeight = angularU ? farSeam.Y : farSeam.X;
        var rimRange = new ParameterInterval(seamAngle, farAngle);
        var ring = angularU ? cap.CreateIsoCurveAtV(rimHeight, rimRange) : cap.CreateIsoCurveAtU(rimHeight, rimRange);
        var branch = Math.Sign(ring.EvaluateWithDerivative(seamAngle).Derivative.Dot(along) * (farAngle - seamAngle));
        if (branch == 0 || !ring.TryReadOffsetCircle(tolerance / 8, out _, out var capSweep) || capSweep > Math.PI + AngularRoundoff)
            return false;
        var rimZ = cap.Evaluate(rim.X, rim.Y).OffsetFrom(origin).Dot(axis);
        var otherZ = cap.Evaluate(farSeam.X, farSeam.Y).OffsetFrom(origin).Dot(axis);
        var chartScale = (otherZ - rimZ) / (farHeight - rimHeight);
        if (chartScale == 0 || !double.IsFinite(chartScale))
            return false;

        var roundDomain = round.ActiveSurfaceBounds;
        var v = roundDomain.V;
        var profile = round.CreateIsoCurveAtU(0);
        if (!profile.TryReadOffsetCircle(tolerance / 8, out var circle, out var sweep) || sweep >= Math.PI)
            return false;
        var tangentV = firstIsLevel ? v.Max : v.Min;
        var tangentPoint = profile.Evaluate(tangentV);
        var tangentOffset = tangentPoint.OffsetFrom(origin);
        var tangentRadius = Math.FusedMultiplyAdd(cone.Slope, tangentOffset.Dot(axis), cone.RadiusAtOrigin);
        var normal = axis.Scale(cone.Slope).Subtract(radial);
        var contactDirection = tangentPoint.OffsetFrom(circle.Center).Divide(circle.Radius);
        var factor = -normal.Dot(contactDirection) / (2 * circle.Radius);
        if (!(factor > 0 && tangentRadius > tolerance) ||
            Math.Abs(tangentRadius - tangentOffset.Dot(radial)) > tolerance / 8 ||
            normal.Cross(contactDirection).Length * circle.Radius > tolerance / 8)
            return false;
        var tangent = profile.EvaluateWithDerivative(tangentV).Derivative;
        if (!tangent.TryNormalizeDirection(out var tangentDirection))
            return false;
        // The angular cut advances as the ratio of the inset to cone radius
        // increases. This bound checks its derivative over the circular section.
        var lateral = tangentDirection.Dot(axis) * (firstIsLevel ? -1 : 1);
        if (tangentRadius + Math.Min(0, cone.Slope * circle.Radius * lateral * Math.Tan(sweep / 2)) <= tolerance)
            return false;
        var heightSign = Math.Sign(profile.ControlPoints[^1].OffsetFrom(profile.ControlPoints[0]).Dot(axis));
        if (heightSign == 0)
            return false;
        var previous = profile.ControlPoints[0];
        foreach (var point in profile.ControlPoints[1..])
        {
            if (heightSign * point.OffsetFrom(previous).Dot(axis) < -tolerance / 8)
                return false;
            previous = point;
        }

        section = SurfaceIntersections.FitMonotoneSplineSection(round, roundDomain, cap, window, corner, v, Read, tolerance / 8);
        return true;

        (Point2d First, Point2d Second) Read(double parameter)
        {
            var point = profile.Evaluate(parameter);
            var offset = point.OffsetFrom(origin);
            var z = offset.Dot(axis);
            var y = offset.Dot(radial);
            var radius = Math.FusedMultiplyAdd(cone.Slope, z, cone.RadiusAtOrigin);
            // The inset at tangency is proportional to the squared chord of
            // the round profile. Factor its root before adding any offsets.
            var reach = point.OffsetFrom(tangentPoint).Length * Math.Sqrt(factor * (radius + y));
            var angle = Math.Atan2(reach, y);
            if (!(radius > 0 && angle >= 0 && angle <= capSweep + AngularRoundoff))
                throw new ArithmeticException("The conical end rib leaves its angular window.");
            var q = AngularParameter(angle);
            var h = rimHeight + (z - rimZ) / chartScale;
            var u = branch * reach - offset.Dot(along);
            var roundUv = new Point2d(u, parameter);
            var capUv = angularU ? new Point2d(q, h) : new Point2d(h, q);
            if (!roundDomain.Contains(roundUv, OpenChartRoundoff(roundDomain.U)) ||
                !window.Contains(capUv, Math.Max(OpenChartRoundoff(window.U), OpenChartRoundoff(window.V))))
                throw new ArithmeticException("The conical end rib leaves its active charts.");
            return (roundDomain.Clamp(roundUv), window.Clamp(capUv));
        }

        double AngularParameter(double target)
        {
            if (target == 0)
                return seamAngle;
            var firstFraction = 0d;
            var lastFraction = 1d;
            for (var i = 0; i < 53; i++)
            {
                var middle = double.Lerp(firstFraction, lastFraction, .5);
                var at = ring.Evaluate(double.Lerp(seamAngle, farAngle, middle)).OffsetFrom(origin);
                var angle = Math.Atan2(branch * at.Dot(along), at.Dot(radial));
                if (angle < -AngularRoundoff)
                    angle += Math.Tau;
                if (angle < target)
                    firstFraction = middle;
                else
                    lastFraction = middle;
            }
            return double.Lerp(seamAngle, farAngle, double.Lerp(firstFraction, lastFraction, .5));
        }

        Point3d FarVertex(BrepEdgeUse edgeUse)
        {
            var edge = body.GetEdge(edgeUse.Edge);
            return body.GetVertex((edge.StartVertex == vertex ? edge.EndVertex : edge.StartVertex)!.Value).Point;
        }
    }
}
