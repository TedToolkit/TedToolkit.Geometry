// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the closed-form ball at a tangent edge and the whole-face refusal in
// solidcore/src/blend/fillet_exact.rs and blend/fillet_exact/past_end.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadPastCylinderRoundEnd(Brep body, BrepEdgeRound selection, CancellationToken cancellationToken,
        out (Point3d End, double FitRadius, bool OffsetCollapses) limit) =>
        body.TryReadPastCylinderRoundEnd(selection, cancellationToken, out limit);
}

public sealed partial class Brep
{
    internal bool TryReadPastCylinderRoundEnd(BrepEdgeRound selection, CancellationToken cancellationToken,
        out (Point3d End, double FitRadius, bool OffsetCollapses) limit)
    {
        limit = default;
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)selection.Edge.Index >= (uint)_edges.Length || !(selection.Radius > 0 && double.IsFinite(selection.Radius)) ||
            GetMaterialCensus() != (1, 0) || !IsManifoldSolid || !(Tolerance > 0 && double.IsFinite(Tolerance)))
            return false;
        try
        {
            var edge = GetEdge(selection.Edge);
            if (edge.CurveLabel is not null || edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                GetRadialEdgeUses(selection.Edge) is not [var first, var second] || first.Face == second.Face ||
                !(edge.Tolerance > 0 && edge.Tolerance <= Tolerance))
                return false;
            var (wall, pocket) = GetFace(first.Face).SurfaceLabel is CylinderFaceLabel
                ? (first.Face, second.Face) : (second.Face, first.Face);
            var cylinderFace = GetFace(wall);
            var sphereFace = GetFace(pocket);
            if (cylinderFace is not { SurfaceLabel: CylinderFaceLabel cylinder, Loops.Length: 1,
                    DraftedSurface: null, ProceduralBlend: null, ProceduralSweep: null } ||
                sphereFace is not { SurfaceLabel: SphereFaceLabel sphere, DraftedSurface: null,
                    ProceduralBlend: null, ProceduralSweep: null } || !(selection.Radius <= cylinder.Radius) ||
                cylinderFace.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2 } patch ||
                !patch.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
                !sphereFace.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)))
                return false;
            var proof = Math.Min(edge.Tolerance, Tolerance) / 32;
            if (!(proof > 0) || !HasPastEndSupportSense(wall, pocket, cylinder, sphere) ||
                !HasPastEndOffsetSense(selection.Edge, wall, pocket) ||
                !TryReadPastEndTangentRail(wall, selection.Edge, start, cylinder, proof, out var firstRail) ||
                !TryReadPastEndTangentRail(wall, selection.Edge, end, cylinder, proof, out var lastRail) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            if (!TryProvePastCylinderEnd(patch, cylinder, sphere, edge, atStart: true, selection.Radius, firstRail, lastRail,
                    proof, edge.Tolerance, out var fitRadius))
            {
                if (!TryProvePastCylinderEnd(patch, cylinder, sphere, edge, atStart: false, selection.Radius, lastRail, firstRail,
                        proof, edge.Tolerance, out fitRadius))
                    return false;
                firstRail = lastRail;
            }
            limit = (firstRail.End, fitRadius, selection.Radius == cylinder.Radius);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool HasPastEndSupportSense(BrepFaceId wall, BrepFaceId pocket, CylinderFaceLabel cylinder, SphereFaceLabel sphere)
    {
        var wallForm = GetFace(wall).Surface;
        var wallUv = wallForm.ActiveSurfaceBounds.Midpoint;
        var radial = wallForm.Evaluate(wallUv.X, wallUv.Y).OffsetFrom(cylinder.Frame.Origin);
        var axis = cylinder.Frame.ZAxis;
        var sphereForm = GetFace(pocket).Surface;
        var sphereUv = sphereForm.ActiveSurfaceBounds.Midpoint;
        var intoPocket = sphere.Frame.Origin.OffsetFrom(sphereForm.Evaluate(sphereUv.X, sphereUv.Y));
        return radial.Subtract(axis.Scale(radial.Dot(axis))).TryNormalizeDirection(out var wallOutward) &&
            intoPocket.TryNormalizeDirection(out var pocketOutward) &&
            TryGetFaceNormalAtUv(ReadOutwardFaceUse(wall), wallUv, out var wallNormal) &&
            wallNormal.Direction.Dot(wallOutward) > .5 + 2 * wallNormal.ErrorBound &&
            TryGetFaceNormalAtUv(ReadOutwardFaceUse(pocket), sphereUv, out var pocketNormal) &&
            pocketNormal.Direction.Dot(pocketOutward) > .5 + 2 * pocketNormal.ErrorBound;
    }

    private bool HasPastEndOffsetSense(BrepEdgeId edge, BrepFaceId wall, BrepFaceId pocket)
    {
        if (!TryReadRollingBallGuide(edge, 1, 1, out var guide))
            return false;
        var offsets = guide.Offsets;
        // The signed guide offsets follow the natural face charts. Both ball centres must move into material.
        var wallOffset = ReadOutwardFaceUse(wall).IsReversed ? 1 : -1;
        var pocketOffset = ReadOutwardFaceUse(pocket).IsReversed ? 1 : -1;
        return offsets.FirstFace == wall && offsets.SecondFace == pocket &&
                   offsets.FirstOffset == wallOffset && offsets.SecondOffset == pocketOffset ||
               offsets.FirstFace == pocket && offsets.SecondFace == wall &&
                   offsets.FirstOffset == pocketOffset && offsets.SecondOffset == wallOffset;
    }

    private bool TryReadPastEndTangentRail(BrepFaceId wall, BrepEdgeId guide, BrepVertexId end,
        CylinderFaceLabel cylinder, double proof, out (Point3d End, Point3d Opposite, int RadialAxis, int Sign) rail)
    {
        rail = default;
        var candidates = GetFaceEdgeIds(wall).Where(id => id != guide &&
            (GetEdge(id).StartVertex == end || GetEdge(id).EndVertex == end)).ToArray();
        if (candidates is not [var id] || GetRadialEdgeUses(id) is not [var a, var b] ||
            a.Face == b.Face || a.Face != wall && b.Face != wall ||
            GetFace(a.Face == wall ? b.Face : a.Face) is not { Plane: { } plane, ProceduralBlend: null,
                ProceduralSweep: null, DraftedSurface: null })
            return false;
        var edge = GetEdge(id);
        var starts = edge.StartVertex == end;
        if ((starts ? edge.EndVertex : edge.StartVertex) is not { } opposite ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                { Degree: 1, ControlPoints: [var startControl, var endControl] } line ||
            !(line.Weights.IsEmpty || line.Weights is [var w, var v] && w == v && w > 0) ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var planeNormal))
            return false;

        var point = GetVertex(end).Point;
        var other = GetVertex(opposite).Point;
        var frame = cylinder.Frame;
        var local = frame.ToLocal(point);
        var localOther = frame.ToLocal(other);
        var radialAxis = Math.Abs(local.X) > Math.Abs(local.Y) ? 0 : 1;
        var sign = (radialAxis == 0 ? local.X : local.Y) < 0 ? -1 : 1;
        var radial = (radialAxis == 0 ? frame.XAxis : frame.YAxis).Scale(sign);
        var radius = cylinder.Radius;
        if (!OnRuling(local) || !OnRuling(localOther) || !(Math.Abs(local.Z - localOther.Z) > 32 * proof) ||
            planeNormal.Cross(radial).Length * radius > proof ||
            Math.Abs(point.GetSignedProjection(plane.Origin, planeNormal)) > proof ||
            Math.Abs(other.GetSignedProjection(plane.Origin, planeNormal)) > proof ||
            !PointsAgree(point, starts ? startControl : endControl) || !PointsAgree(other, starts ? endControl : startControl))
            return false;
        rail = (point, other, radialAxis, sign);
        return true;

        bool OnRuling(Point3d p) => radialAxis == 0 ? double.Hypot(p.X - sign * radius, p.Y) <= proof :
            double.Hypot(p.X, p.Y - sign * radius) <= proof;
        bool PointsAgree(Point3d p, Point3d q) => CurveGapQueries.TryBoundPointDistance(p, q, out var gap) && gap <= proof;
    }

    private bool TryProvePastCylinderEnd(BSplineSurface patch, CylinderFaceLabel cylinder, SphereFaceLabel sphere,
        BrepEdge guide, bool atStart, double requested,
        (Point3d End, Point3d Opposite, int RadialAxis, int Sign) near,
        (Point3d End, Point3d Opposite, int RadialAxis, int Sign) far, double proof, double edgeZone, out double retry)
    {
        retry = 0;
        if (near.RadialAxis == far.RadialAxis || !(cylinder.Radius > 32 * proof) || patch.Weights.IsEmpty)
            return false;
        foreach (var weight in patch.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;

        var frame = cylinder.Frame;
        var x = Unit(new RoundedVector3d(frame.XAxis));
        var axis = Unit(x.Cross(new(frame.YAxis)));
        var y = axis.Cross(x);
        var farDirection = (far.RadialAxis == 0 ? x : y) * far.Sign;
        var nearDirection = (near.RadialAxis == 0 ? x : y) * near.Sign;
        var center = new RoundedVector3d(sphere.Frame.Origin);
        var axisPoint = new RoundedVector3d(frame.Origin);
        var nearPoint = new RoundedVector3d(near.End) - center;
        if (nearPoint.Dot(axis).Low > 0)
            axis *= -1;

        // Positive rational weights place the patch inside these projected control bounds.
        // All feet are on the same side of the sphere's axial station, so only its lower root applies.
        foreach (var control in patch.ControlPoints)
        {
            var c = new RoundedVector3d(control);
            if (!((c - center).Dot(axis).High < -Tolerance && (c - axisPoint).Dot(farDirection).Low >= -proof &&
                (c - axisPoint).Dot(nearDirection).Low >= -proof))
                return false;
        }
        var offset = axisPoint - center;
        var a = offset.Dot(farDirection);
        var b = offset.Dot(nearDirection);
        var radius = cylinder.Radius;
        var sphereRadius = (RoundedInterval)sphere.Radius;
        var height = Root(sphereRadius.Square() - a.Square() - (b + radius).Square());
        if (!(a.Low > 0 && b.High < 0 && height.IsFinite && height.Low > 0 && (sphereRadius + b + radius).Low > 0))
            return false;
        var section = new PastCylinderEndSection(radius, sphereRadius, a, b, height);
        if (!MatchesEnd(nearPoint, a, b + radius, 0d - height) ||
            !MatchesEnd(new RoundedVector3d(far.End) - center, a + radius, b, section.FarHeight(0)))
            return false;

        var tangentLength = Root(a.Square() + height.Square());
        var idealOrigin = center + farDirection * a + nearDirection * (b + radius) - axis * height;
        var idealDirection = (axis * a + farDirection * height) / tangentLength;
        var parameter = atStart ? guide.Interval.Min : guide.Interval.Max;
        var knotSide = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        if (!SurfaceCertification.TryReadGapCurveJet(guide.Curve, parameter, 1, knotSide, out var jet))
            return false;
        var authoredDirection = Unit(jet.First * (atStart ? 1 : -1));
        var originGap = (jet.Position - idealOrigin).ScaledLength();
        var directionGap = (authoredDirection - idealDirection).ScaledLength();
        if (!(originGap.High <= proof && authoredDirection.Dot(axis).Low > 0 && authoredDirection.Dot(farDirection).Low > 0))
            return false;

        // For every centre in the quarter, the distance to the ideal end is bounded by the
        // sum of its axial separation and at most two cylinder radii transversely. Charge both
        // the authored endpoint displacement and the difference of the directed unit tangents.
        var margin = Math.BitIncrement(2 * Tolerance);
        var largestPlaneGap = PlaneGap(requested);
        var slopeLower = height.TightDivide(tangentLength);
        if (!(largestPlaneGap.TightDivide(slopeLower).High <= proof))
            return false;
        var radialAllowance = Math.BitIncrement(proof / radius);
        if (!OnBothFiniteRails(requested) ||
            !((section.PlaneSide(requested, radialAllowance).TightDivide(tangentLength) + largestPlaneGap).High < -margin &&
                (section.PlaneSide(0).TightDivide(tangentLength) - PlaneGap(0)).Low > margin))
            return false;

        // Both axial stations move strictly down their held rulings from the matched source ends to the requested points.
        // The analytic far ruling gives the suggested open limit. The actual end-plane test below certifies the retry.
        var low = 0d;
        var high = requested;
        for (var i = 0; i < 64; i++)
        {
            var middle = double.Lerp(low, high, .5);
            if (!(low < middle && middle < high))
                break;
            var side = section.PlaneSide(middle);
            if (side.Low > 0)
                low = middle;
            else if (side.High < 0)
                high = middle;
            else
                break;
        }
        var safe = ((RoundedInterval)low).TightSubtract(((RoundedInterval)edgeZone).TightMultiply(1000)).Low;
        if (!(safe > 0) || !OnBothFiniteRails(safe) ||
            !((section.PlaneSide(safe).TightDivide(tangentLength) - PlaneGap(safe)).Low > margin))
            return false;
        retry = safe;
        return true;

        bool MatchesEnd(RoundedVector3d point, RoundedInterval farCoordinate, RoundedInterval nearCoordinate, RoundedInterval axial) =>
            new RoundedVector3d(point.Dot(farDirection) - farCoordinate, point.Dot(nearDirection) - nearCoordinate,
                point.Dot(axis) - axial).ScaledLength().High <= proof;

        RoundedInterval PlaneGap(double rollingRadius) => originGap.TightAdd(directionGap.TightMultiply(
            sphereRadius.TightAdd(rollingRadius).TightAdd(height).TightAdd(((RoundedInterval)radius).TightMultiply(2))));

        bool OnBothFiniteRails(double rollingRadius) =>
            OnRail(near.End, near.Opposite, section.NearHeight(rollingRadius)) &&
            OnRail(far.End, far.Opposite, section.FarHeight(rollingRadius));

        bool OnRail(Point3d start, Point3d end, RoundedInterval station)
        {
            var first = (new RoundedVector3d(start) - center).Dot(axis);
            var last = (new RoundedVector3d(end) - center).Dot(axis);
            return (station - last).Low > proof && (first - station).Low > proof;
        }
    }

    private static RoundedVector3d Unit(RoundedVector3d vector) => vector / vector.ScaledLength();

    private static RoundedInterval Root(RoundedInterval square) => square.IsFinite && square.Low >= 0
        ? RoundedInterval.Outward(Math.Sqrt(square.Low), Math.Sqrt(square.High))
        : RoundedInterval.Whole;

    private readonly record struct PastCylinderEndSection(double Radius, RoundedInterval SphereRadius, RoundedInterval FarBias,
        RoundedInterval NearBias, RoundedInterval EndHeight)
    {
        internal RoundedInterval NearHeight(double radius) => 0d - Root((SphereRadius + radius).Square() - FarBias.Square() -
            (NearBias + ((RoundedInterval)Radius).TightSubtract(radius)).Square());

        internal RoundedInterval FarHeight(double radius, double nearAllowance = 0)
        {
            var radial = ((RoundedInterval)Radius).TightSubtract(radius);
            // FarBias is positive and NearBias negative. The quadrant maximizes the sphere's
            // transverse squared distance at the far ruling, plus the bounded near-axis overrun.
            var transverse = (FarBias + radial).Square() + NearBias.Square() + 2 * radial * NearBias * -nearAllowance;
            return 0d - Root((SphereRadius + radius).Square() - transverse);
        }

        internal RoundedInterval PlaneSide(double radius, double nearAllowance = 0) =>
            FarBias * (FarHeight(radius, nearAllowance) + EndHeight) + EndHeight * ((RoundedInterval)Radius).TightSubtract(radius);
    }
}
