// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the joined offset expansion in blend/fillet_section/station.rs for a cylindrical quarter and its planar continuation.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record NearFocalRoundPatch(BrepEdgeId Guide, BrepFaceId OuterFace, BSplineSurface Form,
        ICurve3d OuterTrim, ICurve3d PocketTrim, double FormBound, double OuterLift, double PocketLift)
    {
        internal ParameterInterval Clock => Form.ActiveSurfaceBounds.U;
    }

    internal sealed record NearFocalRoundLowerEnd(BrepFaceId Face, BrepEdgeId OuterEdge, double OuterParameter,
        BrepEdgeId PocketEdge, double PocketParameter, BSplineCurve Section, ICurve3d PlaneTrim, double Lift);

    internal sealed record NearFocalRoundPair(BrepFaceId Pocket, BrepVertexId Joint, BrepEdgeId TangentSeam,
        NearFocalRoundPatch Cylinder, NearFocalRoundPatch Plane, BSplineCurve JointSection, double JointLift,
        NearFocalRoundLowerEnd LowerEnd, ExactRoundBuilder.CylinderRetryHeldEnd UpperEnd);

    internal NearFocalRoundPair? PrepareNearFocalRoundPair(ReadOnlySpan<BrepEdgeRound> selection, double tolerance,
        CancellationToken token = default)
    {
        token.ThrowIfCancellationRequested();
        if (selection is not [var a, var b] || a.Edge == b.Edge || a.Radius != b.Radius ||
            (uint)a.Edge.Index >= (uint)_edges.Length || (uint)b.Edge.Index >= (uint)_edges.Length ||
            !(tolerance > 0 && tolerance <= Tolerance && a.Radius > 32 * tolerance && double.IsFinite(a.Radius)) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return null;

        try
        {
            var candidate = ReadNearFocalPairSupports(a.Edge, b.Edge) ?? ReadNearFocalPairSupports(b.Edge, a.Edge);
            if (candidate is not { } sites)
                return null;
            var (curved, flat, wall, plane, pocket) = sites;
            var curvedEdge = GetEdge(curved);
            var flatEdge = GetEdge(flat);
            var tubeFace = GetFace(wall);
            var planeFace = GetFace(plane);
            var sphereFace = GetFace(pocket);
            var radius = a.Radius;
            if (curvedEdge is not { StartVertex: { } joint, EndVertex: { } upper, MassAttribute: null } ||
                flatEdge is not { StartVertex: { } lower, EndVertex: { } end, MassAttribute: null } || end != joint ||
                tubeFace is not { SurfaceLabel: CylinderFaceLabel tube, MassAttribute: null } ||
                planeFace is not { Plane: { } planeSupport, MassAttribute: null } ||
                sphereFace is not { SurfaceLabel: SphereFaceLabel sphere, MassAttribute: null } ||
                tubeFace.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2 } ||
                !(tube.Radius - radius > 32 * tolerance && tube.Radius - radius < tube.Radius / 16) ||
                !IsCoordinateFrame(tube.Frame) || !HasPastEndSupportSense(wall, pocket, tube, sphere) ||
                !HasPastEndOffsetSense(curved, wall, pocket) || !HasPastEndOffsetSense(flat, plane, pocket) ||
                !tubeFace.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(tube.Frame, tube.Radius)) ||
                !sphereFace.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return null;

            if (ReadRetryHeldEnd(curved, wall, pocket, joint, curvedEdge, tube, sphere, tolerance / 8) is not { } tangent ||
                tangent.PlaneFace != plane || tangent.PocketContinuation != flat ||
                ReadRetryHeldEnd(curved, wall, pocket, upper, curvedEdge, tube, sphere, tolerance / 8) is not { } upperEnd ||
                upperEnd.PlaneFace == plane || ReadNearFocalLowerIncidence(flat, lower, plane, pocket) is not { } lowerIncidence ||
                ReadNearFocalGuideClock(curved, wall) is not { } cylinderClock || ReadNearFocalGuideClock(flat, plane) is not { } planeClock)
                return null;

            var charts = NearFocalRoundCharts.Create(tubeFace, planeSupport, tube, sphere, cylinderClock, planeClock, radius, tolerance);
            if (charts is null ||
                charts.Build(curved, wall, cylinderClock, tubeFace, sphereFace, cylindrical: true, token) is not { } cylinderPatch ||
                charts.Build(flat, plane, planeClock, planeFace, sphereFace, cylindrical: false, token) is not { } planePatch)
                return null;

            var sectionClock = new ParameterInterval(0, 1);
            var first = cylinderPatch.Form.CreateIsoCurveAtU(cylinderPatch.Clock.Min);
            var second = planePatch.Form.CreateIsoCurveAtU(planePatch.Clock.Max);
            if (!first.TryBoundCorrespondenceGap(sectionClock, second, sectionClock, out var seam, cancellationToken: token) ||
                !(seam <= tolerance / 8))
                return null;

            var (floor, outerEdge, pocketEdge) = lowerIncidence;
            var floorFace = GetFace(floor);
            var rib = planePatch.Form.CreateIsoCurveAtU(planePatch.Clock.Min);
            if (!AffineSurfaceChart.TryCreate(floorFace.Surface, out _) ||
                !TryPrepareNearFocalTrim(rib, floorFace, tolerance, token, out var floorTrim, out var floorLift) ||
                !TryReadNearFocalLowerClock(outerEdge, rib.Evaluate(sectionClock.Min), tolerance / 8, out var outerClock) ||
                !TryReadNearFocalLowerClock(pocketEdge, rib.Evaluate(sectionClock.Max), tolerance / 8, out var pocketClock))
                return null;
            return new(pocket, joint, tangent.TangentRuling, cylinderPatch, planePatch, first, seam,
                new(floor, outerEdge, outerClock, pocketEdge, pocketClock, rib, floorTrim, floorLift), upperEnd);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private (BrepEdgeId Curved, BrepEdgeId Flat, BrepFaceId Wall, BrepFaceId Plane, BrepFaceId Pocket)?
        ReadNearFocalPairSupports(BrepEdgeId curved, BrepEdgeId flat)
    {
        if (GetRadialEdgeUses(curved) is not [var a, var b] || GetRadialEdgeUses(flat) is not [var c, var d] || a.Face == b.Face || c.Face == d.Face)
            return null;
        var wall = GetFace(a.Face).SurfaceLabel is CylinderFaceLabel ? a.Face : b.Face;
        var pocket = wall == a.Face ? b.Face : a.Face;
        if (GetFace(wall).SurfaceLabel is not CylinderFaceLabel || GetFace(pocket).SurfaceLabel is not SphereFaceLabel ||
            c.Face != pocket && d.Face != pocket)
            return null;
        var plane = c.Face == pocket ? d.Face : c.Face;
        return GetFace(plane).Plane is not null ? (curved, flat, wall, plane, pocket) : null;
    }

    private (BrepFaceId Face, BrepEdgeId Outer, BrepEdgeId Pocket)? ReadNearFocalLowerIncidence(BrepEdgeId guide, BrepVertexId vertex,
        BrepFaceId plane, BrepFaceId pocket)
    {
        var pocketEdges = GetFaceEdgeIds(pocket).Where(id => id != guide && IsIncident(id)).ToArray();
        if (pocketEdges is not [var aperture] || GetRadialEdgeUses(aperture) is not [var a, var b] || a.Face == b.Face ||
            a.Face != pocket && b.Face != pocket)
            return null;
        var face = a.Face == pocket ? b.Face : a.Face;
        if (face == plane || GetFace(face) is not { Plane: not null, MassAttribute: null } ||
            GetFaceEdgeIds(plane).Intersect(GetFaceEdgeIds(face)).Where(IsIncident).ToArray() is not [var side])
            return null;
        return (face, side, aperture);

        bool IsIncident(BrepEdgeId edge) => GetEdge(edge).StartVertex == vertex || GetEdge(edge).EndVertex == vertex;
    }

    private BSplineCurve? ReadNearFocalGuideClock(BrepEdgeId id, BrepFaceId face)
    {
        var clock = GetEdge(id).Interval;
        foreach (var use in GetRadialEdgeUses(id))
        {
            if (use.Face != face)
                continue;
            var trim = GetLoop(GetFace(face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            var spline = BrepCurveGeometry.ReadExactAffineSpline(trim, clock);
            return spline is not null && spline.DomainStart == clock.Min && spline.DomainEnd == clock.Max ? spline : null;
        }
        return null;
    }

    private bool TryReadNearFocalLowerClock(BrepEdgeId edge, Point3d endpoint, double tolerance, out double parameter)
    {
        parameter = 0;
        var clock = GetEdge(edge).Interval;
        if (ClosestPointOnEdge(edge, endpoint, tolerance) is not { Distance: var gap, EdgeParameter: { } t } ||
            !(gap <= tolerance && clock.Min < t && t < clock.Max))
            return false;
        parameter = t;
        return true;
    }

    private static bool IsCoordinateFrame(Frame3d frame) => NearFocalCoordinateAxis(frame.XAxis) &&
        NearFocalCoordinateAxis(frame.YAxis) && NearFocalCoordinateAxis(frame.ZAxis);

    private static bool NearFocalCoordinateAxis(Vector3d axis) => axis is { X: 1 or -1, Y: 0, Z: 0 } or
        { X: 0, Y: 1 or -1, Z: 0 } or { X: 0, Y: 0, Z: 1 or -1 };

    private static bool TryPrepareNearFocalTrim(BSplineCurve rail, BrepFace face, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out ICurve3d? uv, out double bound)
    {
        uv = null;
        var clock = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
        var support = face.Surface;
        var domain = support.ActiveSurfaceBounds;
        if (face.Plane is not null && AffineSurfaceChart.TryCreate(support, out var chart))
            _ = ExactRoundBuilder.TryProjectStraightCliffTrim(rail, chart, tolerance / 8, out uv);
        if (uv is null && support.DropCurve(rail, SurfaceCurveDropBranchSelection.Closest, tolerance / 8, clock, domain,
                keepDistant: false, cancellationToken: token) is [var trace])
            uv = trace.Trace.ParameterCurve;
        bound = 0;
        return uv is not null && CurveGapQueries.TryBoundLiftGapInDomain(rail, uv, support, domain, clock, tolerance,
            token, out bound, allowPolynomialTaylor: true, usePolynomialPieces: true) && bound <= tolerance;
    }
}
