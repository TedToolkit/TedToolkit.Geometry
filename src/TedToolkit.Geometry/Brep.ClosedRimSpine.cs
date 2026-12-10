// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the separate endpoint stations used by SolidCore's
// blend/fillet_corner/topology/closed_turn.rs. The traversal precedes the self-mitre.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryTraceClosedRimAsOpen(BrepEdgeId edge, double radius, double tolerance,
        [NotNullWhen(true)] out RollingBallSpine3d? spine, CancellationToken cancellationToken = default)
    {
        spine = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance) && radius > 32 * tolerance && double.IsFinite(radius)) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            GetRadialEdgeUses(edge) is not [var useA, var useB] || useA.Face == useB.Face)
            return false;

        var source = GetEdge(edge);
        if (source.StartVertex is not { } tip || source.EndVertex != tip ||
            source.Curve is not BSplineCurve { Degree: 3, Weights.IsEmpty: true, ControlPoints.Length: 4 } curve ||
            !IsSingleSpanRim(curve.Knots, source.Interval, 4) ||
            curve.ControlPoints[0] != GetVertex(tip).Point || curve.ControlPoints[^1] != curve.ControlPoints[0] ||
            !TryReadRollingBallGuide(edge, radius, radius, out var guide))
            return false;

        var aIsWall = GetFace(useA.Face).Plane is null;
        var (wallUse, capUse) = aIsWall ? (useA, useB) : (useB, useA);
        var wall = GetFace(wallUse.Face);
        var cap = GetFace(capUse.Face);
        if (wall is not { Plane: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, Loops: [var wallLoop] } ||
            cap is not { Plane: { } plane, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, Loops: [var capLoop] } ||
            GetLoop(capLoop).Edges is not [{ Edge: var only }] || only != edge ||
            !TryReadRadialFaceSides(wallUse.Face, capUse.Face, out var materialWall, out var materialCap, requireMaterial: true))
            return false;

        if (!TryReadClosedRimCapAxis(cap, curve.ControlPoints[0], tolerance, out var axis, out _) ||
            !TryReadRimWallClock(wall.Surface, GetLoop(wallLoop).GetTrim(wallUse.TrimIndex).ParameterCurve,
                source.Interval, curve.ControlPoints, curve.ControlPoints[0], axis, (Interval)radius + 16 * tolerance,
                out var clock, out var into, out var depth) ||
            !curve.ControlPoints[1].OffsetFrom(curve.ControlPoints[0]).TryNormalizeDirection(out var right) ||
            !curve.ControlPoints[^1].OffsetFrom(curve.ControlPoints[^2]).TryNormalizeDirection(out var left) ||
            !(right.Subtract(left).Length * radius > 16 * tolerance) ||
            !ProveRegularRimOffset(curve.ControlPoints, axis, radius))
            return false;

        var mid = source.Interval.Midpoint;
        if (!TryGetEdgeUseFaceFrame(capUse, mid, materialCap, out var capFrame) ||
            !TryGetEdgeUseFaceFrame(wallUse, mid, materialWall, out var wallFrame) ||
            capFrame.Normal.Direction.Dot(into) < 1 - 1e-12 ||
            !curve.EvaluateJet(mid, SplineKnotSide.Right).FirstDerivative.TryNormalizeDirection(out var tangent))
            return false;
        // The exact tensor wall is regular, so its material side cannot switch along the profile.
        // The two natural chart signs are those already solved by the ordinary radial guide.
        var inwardOnLeft = into.Cross(tangent).Dot(wallFrame.Normal.Direction);
        var firstIsWall = guide.Offsets.FirstFace == wallUse.Face;
        if (Math.Abs(inwardOnLeft) < 1 - 1e-12 ||
            (firstIsWall ? guide.Offsets.SecondFace : guide.Offsets.FirstFace) != capUse.Face ||
            ((firstIsWall ? guide.Offsets.FirstOffset : guide.Offsets.SecondOffset) < 0) != materialWall.IsReversed ||
            ((firstIsWall ? guide.Offsets.SecondOffset : guide.Offsets.FirstOffset) < 0) != materialCap.IsReversed ||
            !TryBoundEdgeTrimGap(edge, Math.Max(Tolerance, source.Tolerance), out _, cancellationToken))
            return false;

        var side = new OpenRimStationClock(clock, plane, into, Math.CopySign(1, inwardOnLeft),
            radius, depth, firstIsWall);
        return TryTraceEdgeOffsetSpine(guide, out spine, tolerance, side, cancellationToken);
    }

    internal static bool TryReadClosedRimCapAxis(BrepFace cap, Point3d rimPoint, double tolerance,
        out int axis, out Vector3d normal)
    {
        axis = -1;
        normal = default;
        var form = cap.Surface;
        if (cap.Plane is not { } plane || !plane.Normal.TryNormalizeDirection(out var observed) ||
            form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
            form.KnotsU is not [var u0, var u1, var u2, var u3] || u0 != u1 || u2 != u3 ||
            form.KnotsV is not [var v0, var v1, var v2, var v3] || v0 != v1 || v2 != v3)
            return false;

        axis = Math.Abs(observed.X) >= Math.Abs(observed.Y)
            ? Math.Abs(observed.X) >= Math.Abs(observed.Z) ? 0 : 2
            : Math.Abs(observed.Y) >= Math.Abs(observed.Z) ? 1 : 2;
        var sign = Math.CopySign(1, axis == 0 ? observed.X : axis == 1 ? observed.Y : observed.Z);
        normal = axis switch { 0 => new(sign, 0, 0), 1 => new(0, sign, 0), _ => new(0, 0, sign) };
        if (observed.Subtract(normal).Length > CertifiedGeometry.Gamma(64))
            return false;

        // The actual cap chart remains in use. Bound its normal departure from
        // the exact wall row over the bilinear rectangle, including form debit.
        var height = ClosedRimAxis(rimPoint, axis);
        var gap = 0d;
        foreach (var control in form.ControlPoints)
            gap = Math.Max(gap, ((Interval)ClosedRimAxis(control, axis) - height).Magnitude);
        var chartDebit = BoundEdgeTrimPlaneForm(plane, form);
        return ((Interval)gap).TightAdd(chartDebit).High <= tolerance / 64;
    }

    internal readonly record struct RimWallClock(ParameterInterval Guide, Point2d Start, Point2d End,
        bool ProfileIsU, double OtherSweep)
    {
        public Point2d Read(double parameter, double depthFraction)
        {
            var fraction = parameter == Guide.Max ? 1 : (parameter - Guide.Min) / Guide.Length;
            return ProfileIsU
                ? new(double.Lerp(Start.X, End.X, fraction), double.Lerp(Start.Y, OtherSweep, depthFraction))
                : new(double.Lerp(Start.X, OtherSweep, depthFraction), double.Lerp(Start.Y, End.Y, fraction));
        }
    }

    private static bool TryReadRimWallClock(BSplineSurface wall, ICurve3d? trim, ParameterInterval guide,
        ReadOnlySpan<Point3d> leader, Point3d planePoint, int axis, Interval minimumDepth,
        out RimWallClock clock, out Vector3d into,
        out double depth)
    {
        clock = default;
        into = default;
        depth = 0;
        if (!wall.Weights.IsEmpty || wall.ControlPoints.Length != 8 ||
            (wall.DegreeU, wall.DegreeV) is not ((3, 1) or (1, 3)) ||
            trim is not (LineSegment3d or BSplineCurve { Degree: 1, Weights.IsEmpty: true, ControlPoints.Length: 2 }
                or BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 }))
            return false;
        var profileIsU = wall.DegreeU == 3;
        var bounds = wall.ActiveSurfaceBounds;
        var profile = profileIsU ? bounds.U : bounds.V;
        var sweep = profileIsU ? bounds.V : bounds.U;
        if (!IsSingleSpanRim(profileIsU ? wall.KnotsU : wall.KnotsV, profile, 4) ||
            !IsSingleSpanRim(profileIsU ? wall.KnotsV : wall.KnotsU, sweep, 2))
            return false;
        var start = EvaluateUv(trim, 0);
        var end = EvaluateUv(trim, 1);
        var (profileStart, profileEnd, launch, stop) = profileIsU
            ? (start.X, end.X, start.Y, end.Y) : (start.Y, end.Y, start.X, end.X);
        var forward = profileStart == profile.Min && profileEnd == profile.Max;
        if (!forward && (profileStart != profile.Max || profileEnd != profile.Min) ||
            launch != stop || launch != sweep.Min && launch != sweep.Max)
            return false;
        var near = launch == sweep.Min ? 0 : 1;
        var otherSweep = near == 0 ? sweep.Max : sweep.Min;
        var firstHeight = ClosedRimAxis(planePoint, axis);
        var nextHeight = 0d;
        for (var i = 0; i < leader.Length; i++)
        {
            var profileIndex = forward ? i : leader.Length - 1 - i;
            var origin = profileIsU ? profileIndex * 2 + near : near * 4 + profileIndex;
            var far = profileIsU ? profileIndex * 2 + 1 - near : (1 - near) * 4 + profileIndex;
            var p = leader[i];
            var q = wall.ControlPoints[far];
            if (wall.ControlPoints[origin] != p || ClosedRimAxis(p, axis) != firstHeight ||
                ClosedRimPlane(p, axis) != ClosedRimPlane(q, axis))
                return false;
            if (i == 0)
                nextHeight = ClosedRimAxis(q, axis);
            else if (ClosedRimAxis(q, axis) != nextHeight)
                return false;
        }
        var length = (Interval)nextHeight - firstHeight;
        var lower = length.Low > 0 ? length.Low : -length.High;
        if (!(lower > minimumDepth.High && double.IsFinite(lower)))
            return false;
        // Use the stored coordinate difference as the affine rate and reserve its outward
        // lower bound for clearance. The station solve then verifies the actual spatial lift.
        var signed = Math.CopySign(1, nextHeight - firstHeight);
        into = axis switch { 0 => new(signed, 0, 0), 1 => new(0, signed, 0), _ => new(0, 0, signed) };
        depth = Math.Abs(nextHeight - firstHeight);
        if (!double.IsFinite(depth))
            return false;
        clock = new(guide, start, end, profileIsU, otherSweep);
        return true;
    }

    private static bool IsSingleSpanRim(ReadOnlySpan<double> knots, ParameterInterval range, int multiplicity)
    {
        if (knots.Length != 2 * multiplicity || !(range.Length > 0 && double.IsFinite(range.Length)))
            return false;
        for (var i = 0; i < multiplicity; i++)
            if (knots[i] != range.Min || knots[i + multiplicity] != range.Max)
                return false;
        return true;
    }

    private static double ClosedRimAxis(Point3d point, int axis) =>
        axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };

    private static Point2d ClosedRimPlane(Point3d point, int axis) =>
        axis switch { 0 => new(point.Y, point.Z), 1 => new(point.Z, point.X), _ => new(point.X, point.Y) };

    private readonly record struct RimIntervalVector(Interval X, Interval Y)
    {
        public static RimIntervalVector operator -(RimIntervalVector a, RimIntervalVector b) => new(a.X - b.X, a.Y - b.Y);
        public static RimIntervalVector operator +(RimIntervalVector a, RimIntervalVector b) => new(a.X + b.X, a.Y + b.Y);
        public static RimIntervalVector operator *(RimIntervalVector a, double scale) => new(a.X * scale, a.Y * scale);

        public static RimIntervalVector Read(Point2d value) => new(value.X, value.Y);
        public Interval Cross(RimIntervalVector second) => X * second.Y - Y * second.X;
        public RimIntervalVector Hull(RimIntervalVector second) => new(X.Hull(second.X), Y.Hull(second.Y));
    }

    private static bool ProveRegularRimOffset(ReadOnlySpan<Point3d> controls, int axis, double radius)
    {
        // In the basis (P1-P0,P2-P0) a closed cubic has nonnegative coordinates
        // (3(1-t)^2 t,3(1-t)t^2), and the coordinate ratio recovers t in the open interval.
        var p = RimIntervalVector.Read(ClosedRimPlane(controls[0], axis));
        var a = RimIntervalVector.Read(ClosedRimPlane(controls[1], axis)) - p;
        var b = RimIntervalVector.Read(ClosedRimPlane(controls[2], axis)) - p;
        var crossing = a.Cross(b);
        if (!(crossing.Low > 0 || crossing.High < 0))
            return false;

        var d0 = a * 3;
        var d1 = (b - a) * 3;
        var d2 = b * -3;
        return Prove(d0, d1, d2, (d1 - d0) * 2, (d2 - d1) * 2, 0);

        bool Prove(RimIntervalVector first, RimIntervalVector middle, RimIntervalVector last,
            RimIntervalVector accelerationStart, RimIntervalVector accelerationEnd, int depth)
        {
            var speed = first.Hull(middle).Hull(last);
            var acceleration = accelerationStart.Hull(accelerationEnd);
            var speedSquared = speed.X.Square() + speed.Y.Square();
            var bend = (speed.Cross(acceleration) * radius).Square();
            // |r curvature| < 1 proves that the inward offset branch stays regular.
            var speedSixth = speedSquared * speedSquared * speedSquared;
            if (speedSquared.Low > 0 && double.IsFinite(bend.High) && bend.High < speedSixth.Low)
                return true;
            if (depth == 10)
                return false;
            var left = (first + middle) * .5;
            var right = (middle + last) * .5;
            var center = (left + right) * .5;
            var accelerationMiddle = (accelerationStart + accelerationEnd) * .5;
            return Prove(first, left, center, accelerationStart, accelerationMiddle, depth + 1) &&
                Prove(center, right, last, accelerationMiddle, accelerationEnd, depth + 1);
        }
    }

    internal readonly record struct OpenRimStationClock(RimWallClock Wall, PlanarSurface3d Cap, Vector3d Into,
        double Turn, double Radius, double Depth, bool WallIsFirst)
    {
        public bool TryRead(double parameter, CurveDerivatives3d guide, double fraction,
            out Point2d first, out Point2d second, out Point3d expectedCenter, out Point3d capFoot, out Point3d wallFoot)
        {
            first = second = default;
            expectedCenter = capFoot = wallFoot = default;
            if (!guide.FirstDerivative.TryNormalizeDirection(out var tangent))
                return false;
            var radius = Radius * fraction;
            var radial = Into.Cross(tangent).Scale(Turn);
            capFoot = guide.Position.Along(radial, radius);
            wallFoot = guide.Position.Along(Into, radius);
            expectedCenter = wallFoot.Along(radial, radius);
            if (!Cap.TryDropPoint(capFoot, out var cap))
                return false;
            var wall = Wall.Read(parameter, radius / Depth);
            (first, second) = WallIsFirst ? (wall, cap.Parameters) : (cap.Parameters, wall);
            return true;
        }

        public bool Matches(RollingBallSpineSample sample, Point3d center, Point3d cap, Point3d wall, double tolerance)
        {
            var (capPoint, wallPoint) = WallIsFirst
                ? (sample.SecondContact, sample.FirstContact) : (sample.FirstContact, sample.SecondContact);
            return sample.Center.OffsetFrom(center).Length <= tolerance &&
                capPoint.OffsetFrom(cap).Length <= tolerance && wallPoint.OffsetFrom(wall).Length <= tolerance;
        }
    }
}
