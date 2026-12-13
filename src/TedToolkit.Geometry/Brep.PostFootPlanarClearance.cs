// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts authored rim and oblique clearance for separate post-foot blend ends.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static double PostFootArithmeticReach(double tolerance, double a, double b, double c) =>
        Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(128) * Math.Max(1, Math.Max(a, Math.Max(b, c)))));

    private bool ProvesRoundedPostFootRim(PostFootSeparateEnd end, BrepVertexId corner, Point3d at, Point3d heldAcross,
        Vector3d across, double tolerance, CancellationToken token)
    {
        var reach = PostFootArithmeticReach(tolerance, at.MaximumMagnitude, heldAcross.MaximumMagnitude, 0);
        var side = GetFace(end.OpeningWall);
        var floor = GetFace(end.Floor);
        if (end.ConsumedRimEnd is not null || side.Plane is not { } sidePlane || floor.Plane is not { } floorPlane ||
            !TryReadPostFootCardinal(sidePlane.Normal, out var sideAxis) || !TryReadPostFootCardinal(floorPlane.Normal, out var floorAxis) ||
            sideAxis.Component == floorAxis.Component || sideAxis.Read(across) != 0 || floorAxis.Read(across) != 0 ||
            !LiesOnPostFootLevel(sidePlane, sideAxis, sideAxis.Read(at)) || !LiesOnPostFootLevel(floorPlane, floorAxis, floorAxis.Read(at)) ||
            !TryReadPostFootRay(end.OpeningRim, corner, reach, token, out var ray) ||
            ray.Direction.Subtract(across).Length > CertifiedGeometry.Gamma(64) ||
            !BindsRoundedPostFootRimTrims(end, sideAxis, floorAxis, at))
            return false;
        // The carrier and its two UV lifts have already been proved on their original clock.
        // Use the exact intersection direction of their supports only for the clearance axes.
        var offset = new RoundedVector3d(heldAcross) - new RoundedVector3d(at);
        var axis = new RoundedVector3d(across);
        return offset.Dot(axis).Low > reach && offset.Cross(axis).ScaledLength().High <= reach;
    }

    private bool BindsRoundedPostFootRimTrims(PostFootSeparateEnd end, PostFootCardinal sideAxis, PostFootCardinal floorAxis,
        Point3d at)
    {
        var rim = GetEdge(end.OpeningRim);
        if (BrepCurveGeometry.ReadExactAffineSpline(rim.Curve, rim.Interval) is not
            { Degree: 1, ControlPoints: [var from, var to], Weights.IsEmpty: true })
            return false;
        foreach (var use in GetRadialEdgeUses(end.OpeningRim))
        {
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (face.Plane is not { } plane || trim.Edge != end.OpeningRim)
                return false;
            if (use.Face == end.OpeningWall)
            {
                if (!HasFixedPostFootTrimLevel(plane, trim, rim.Interval, floorAxis, floorAxis.Read(at)))
                    return false;
            }
            else if (use.Face != end.Floor || trim.ParameterCurve is not { } uv ||
                BrepCurveGeometry.ReadExactAffineSpline(uv, rim.Interval) is not
                    { Degree: 1, ControlPoints: [var a, var b], Weights.IsEmpty: true } ||
                !TryLiftPostFootComponent(plane, a, sideAxis, out var x) || x != (RoundedInterval)sideAxis.Read(from) ||
                !TryLiftPostFootComponent(plane, b, sideAxis, out var y) || y != (RoundedInterval)sideAxis.Read(to))
                return false;
        }
        return true;
    }

    private bool HoldsRoundedPostFootRimClocks(Brep assembled, PostFootSeparateEnd end, BrepVertexId corner,
        double tolerance, CancellationToken token)
    {
        var rim = GetEdge(end.OpeningRim);
        var remaining = assembled.GetEdge(end.OpeningRim);
        var far = rim.StartVertex == corner ? rim.EndVertex : rim.EndVertex == corner ? rim.StartVertex : null;
        if (far is not { } oldFar || !remaining.Interval.IsContainedBy(rim.Interval) ||
            GetFace(end.Wall).Plane is not { } wall || !ReferenceEquals(rim.Curve, remaining.Curve))
            return false;
        var outward = ReadOutwardFaceUse(end.Wall);
        var direction = outward.IsReversed ? wall.Normal.Scale(-1) : wall.Normal;
        var at = GetVertex(corner).Point;
        var farPoint = GetVertex(oldFar).Point;
        var reach = PostFootArithmeticReach(tolerance, at.MaximumMagnitude, farPoint.MaximumMagnitude, 0);
        // A strict subset of the same authored spatial and UV clocks has the same original residual.
        // The original roundoff-level agreement is certified separately, and Full checks the exact recorded zones again.
        return ProvesRoundedPostFootRim(end, corner, at, farPoint, direction, tolerance, token) &&
            assembled.TryBoundEdgeTrimGap(end.OpeningRim, reach, out _, token);
    }

    private static bool PostFootTrimSeparates((RoundedInterval X, RoundedInterval Y) first,
        (RoundedInterval X, RoundedInterval Y) second, RoundedInterval horizontal, RoundedInterval vertical)
    {
        static double Center(RoundedInterval x) => x.Low / 2 + x.High / 2;
        var x = Center(second.Y) - Center(first.Y);
        var y = Center(first.X) - Center(second.X);
        if (!double.IsFinite(x) || !double.IsFinite(y) || x == 0 || y == 0)
            return false;
        var trim = Project(first.X, first.Y).Hull(Project(second.X, second.Y));
        var rectangle = Project(horizontal, vertical);
        return trim.IsFinite && rectangle.IsFinite && (trim.High < rectangle.Low || rectangle.High < trim.Low);

        RoundedInterval Project(RoundedInterval u, RoundedInterval v) => u.TightMultiply(x).TightAdd(v.TightMultiply(y));
    }

    private bool ProvesPostFootTrimLevel(BrepEdgeId id, BrepFaceId owner, PlanarSurface3d ownerPlane, BrepTrim trim,
        PostFootCardinal axis, double station)
    {
        if (GetRadialEdgeUses(id) is not [var first, var second] || (first.Face == owner) == (second.Face == owner))
            return false;
        return GetFace(first.Face == owner ? second.Face : first.Face).Plane is { } neighbor &&
            LiesOnPostFootLevel(neighbor, axis, station) && HasFixedPostFootTrimLevel(ownerPlane, trim, GetEdge(id).Interval, axis, station);
    }

    private static bool HasFixedPostFootTrimLevel(PlanarSurface3d plane, BrepTrim trim, ParameterInterval clock,
        PostFootCardinal axis, double station)
    {
        var u = axis.Read(plane.AxisU);
        var v = axis.Read(plane.AxisV);
        var (offset, loss) = FloatingPointExpansion.AddWithResidual(station, -axis.Read(plane.Origin));
        if ((u == 0) == (v == 0) || loss != 0 || trim.ParameterCurve is not { } uv ||
            BrepCurveGeometry.ReadExactAffineSpline(uv, clock) is not
                { Degree: 1, ControlPoints: [var first, var last], Weights.IsEmpty: true })
            return false;
        var limit = offset / (u == 0 ? v : u);
        // Bind the original authored fixed coordinate. The lifted interval may straddle
        // the plane because this quotient is rounded once to the chart's double parameter.
        return double.IsFinite(limit) && (u == 0 ? first.Y == limit && last.Y == limit : first.X == limit && last.X == limit);
    }

    private static bool PostFootPlaneSeparates(PlanarSurface3d plane, PostFootArm arm, double padding)
    {
        // Use the original chart axes to enclose its plane even for a non-cardinal support.
        var normal = new RoundedVector3d(plane.AxisU).Cross(new RoundedVector3d(plane.AxisV));
        var occupied = arm.Occupied;
        var origin = plane.Origin;
        var gap = Contribution(occupied.U, arm.U).TightAdd(Contribution(occupied.V, arm.V))
            .TightAdd(Contribution(occupied.H, arm.H));
        var allowance = normal.ScaledLength().TightMultiply(padding).High;
        return gap.IsFinite && double.IsFinite(allowance) && allowance > 0 && (gap.Low > allowance || gap.High < -allowance);

        RoundedInterval Contribution(RoundedInterval interval, PostFootCardinal axis) =>
            interval.TightSubtract(axis.Read(origin)).TightMultiply(normal.Dot(new RoundedVector3d(Unit(axis))));
    }
}
