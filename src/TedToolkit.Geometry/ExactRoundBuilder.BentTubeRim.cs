// Adapts the closed rolling-ball rim construction in SolidCore's fillet_section/section.rs and fillet_solver.
// Keeps the original wall and caps and relocates only the new blend's seam.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct BentRimSite(RingRail First, RingRail Second, BrepFaceId Wall, BrepFaceId Cap,
        BrepEdgeId Seam, BrepFaceId Far, BrepEdgeId FarRim, Bounds2d Chart, Circle3d Rim);

    internal static bool TryInsertBentTubeRim(Brep body, BrepEdgeId edge, double radius, double maximumDeviation,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace,
        RollingBallSpine3d? traced = null)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (!TryReadBentTubeRim(body, edge, radius, out var site))
                return false;
            var wall = body.GetFace(site.Wall);
            var cap = body.GetFace(site.Cap);
            var seam = body.GetEdge(site.Seam);
            var selected = body.GetEdge(edge);
            var vertex = body.GetVertex(site.First.Vertex);
            var localZone = body.Tolerance;
            foreach (var explicitZone in new[] { wall.Tolerance, cap.Tolerance, seam.Tolerance, selected.Tolerance, vertex.Tolerance })
                if (explicitZone > 0)
                    localZone = Math.Min(localZone, explicitZone);
            var formLimit = Math.Min(maximumDeviation, localZone / 2);
            var motionReserve = ((RoundedInterval)localZone).TightDivide(100000).Low;
            if (!(formLimit > 0 && motionReserve > 0) ||
                traced is null && !body.TryTraceRollingBallSpine(edge, radius, out traced, Math.Min(1e-9, formLimit / 16)) ||
                !traced.IsClosed || traced.FirstFace != site.First.Face || traced.SecondFace != site.Second.Face ||
                !traced.TryCreateRoundSheet(formLimit, out var initial) ||
                initial.Faces[0].ProceduralBlend is not { Definition: CircularRoundSurface3d { RadiusLaw: null } oldDefinition } preview)
                return false;

            var wallFirst = site.Wall == traced.FirstFace;
            var initialWall = initial.Edges[wallFirst ? 0 : 1];
            var range = initialWall.Interval;
            var modeled = preview.NurbsForm;
            if (range != selected.Interval || modeled.DomainU != (range.Min, range.Max) ||
                preview.ParameterMap != ProceduralBlendParameterMap.Identity)
                return false;
            var formDebit = ((RoundedInterval)preview.FormDeviationBound).TightAdd(motionReserve).High;
            var budget = ((RoundedInterval)localZone).TightSubtract(formDebit).TightMultiply(.98).Low;
            if (!(budget > 0) || !TryLocateBentRimSeam(traced, site.Chart, range, wallFirst, cancellationToken, out var cut) ||
                !modeled.TryMoveSmoothSeam(SurfaceParameterAxis.U, cut.Station, budget, out var moved) ||
                !TryBoundBentRimRelocation(modeled, moved, cut.Station, cancellationToken, out var displacement) ||
                displacement > motionReserve)
                return false;

            var movedWall = moved.CreateIsoCurveAtV(wallFirst ? moved.DomainV.Start : moved.DomainV.End);
            var movedCap = moved.CreateIsoCurveAtV(wallFirst ? moved.DomainV.End : moved.DomainV.Start);
            var clock = new ParameterInterval(cut.Station, range.Max + (cut.Station - range.Min));
            if (movedWall.DomainStart != clock.Min || movedWall.DomainEnd != clock.Max ||
                movedCap.DomainStart != clock.Min || movedCap.DomainEnd != clock.Max ||
                !TryBuildBentRimWallGuide(traced, selected, site.Chart, cut, movedWall, range, wallFirst,
                    budget, cancellationToken, out var wallGuide) ||
                !TryBuildBentRimCapGuide(movedCap, cap, site.Rim, budget, cancellationToken, out var capGuide) ||
                !ClearsBentRimFarCap(moved, site.Rim.Center, cap.Plane!, body.GetFace(site.Far).Plane!,
                    body.GetVertex(seam.EndVertex!.Value).Point, ((RoundedInterval)formDebit).TightAdd(budget).High) ||
                !moved.TryGetBoundaryGapBound(SurfaceParameterAxis.U, out var transverse) || transverse > budget)
                return false;

            var seamFraction = (cut.Axial - site.Chart.U.Min) / site.Chart.U.Length;
            var seamParameter = seam.Interval.Evaluate(seamFraction);
            if (!(seamParameter > seam.Interval.Min && seamParameter < seam.Interval.Max) ||
                !TryTrimBentRimWall(body, site, seamParameter, cut.Axial, wallGuide, budget, cancellationToken, out var wallEdit))
                return false;
            var retainedSeam = wallEdit.ContinuedSeam;
            var join = retainedSeam.Curve.Evaluate(retainedSeam.Interval.Min);
            var movedJoin = movedWall.Evaluate(clock.Min);
            if (!TryBentRimPointGap(join, movedJoin, budget) ||
                !TryBentRimPointGap(join, movedWall.Evaluate(clock.Max, SplineKnotSide.Left), budget) ||
                !TryBentRimPointGap(movedCap.Evaluate(clock.Min), movedCap.Evaluate(clock.Max, SplineKnotSide.Left), budget))
                return false;

            var capEdit = ReplaceBentRimLoops(body, site.Cap, edge, capGuide, null, default, null);
            var movedLeader = oldDefinition.Leader switch
            {
                BSplineCurve spline => (ICurve3d)spline.MoveSeam(cut.Station),
                HomogeneousBSplineCurve spline => spline.MoveSeam(cut.Station),
                _ => null,
            };
            if (movedLeader is null || movedLeader.DomainStart != clock.Min || movedLeader.DomainEnd != clock.Max ||
                !TryBuildBentRimDefinition(oldDefinition, movedLeader, wall.Surface, wallGuide, movedCap, wallFirst,
                    out var definition))
                return false;

            var sheet = BrepPrimitives.CreateCircularRoundSheet(moved, null);
            cancellationToken.ThrowIfCancellationRequested();
            sheet = sheet.WithProceduralBlend(new(0), definition, formDebit);
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryFinishRingInsertion(body, site.First, site.Second, wallFirst ? wallEdit : capEdit,
                    wallFirst ? capEdit : wallEdit, sheet, out var candidate) ||
                !RestoreBentRimZones(body, edge, site, candidate, out var result) ||
                result.GetMaterialCensus() != (1, 0) ||
                !ReferenceEquals(result.GetFace(site.Far), body.GetFace(site.Far)) ||
                !ReferenceEquals(result.GetEdge(site.FarRim).Curve, body.GetEdge(site.FarRim).Curve) ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;

            rounded = result;
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadBentTubeRim(Brep body, BrepEdgeId id, double radius, out BentRimSite site)
    {
        site = default;
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (3, 3, 2, 3) ||
            body.GetMaterialCensus() != (1, 0) || !body.IsManifoldSolid || body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
            return false;
        var ring = body.GetEdge(id);
        if (ring.StartVertex is not { } start || ring.EndVertex != start || !ring.Interval.IsBounded ||
            ring.MassAttribute is not null || ring.RayTraversalIsReversed || ring.IsNativeBareLine is not null ||
            ring.CurveLabel is not (null or Circle3d) || body.GetVertex(start).MassAttribute is not null ||
            body.GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face)
            return false;
        var a = body.GetFace(first.Face);
        var b = body.GetFace(second.Face);
        if ((a.Plane is null) == (b.Plane is null))
            return false;
        var wallUse = a.Plane is null ? first : second;
        var capUse = a.Plane is null ? second : first;
        var wall = body.GetFace(wallUse.Face);
        var cap = body.GetFace(capUse.Face);
        var farId = new BrepFaceId(3 - wallUse.Face.Index - capUse.Face.Index);
        var far = body.GetFace(farId);
        if (wall.SurfaceLabel is not null || wall.ProceduralBlend is not null || wall.ProceduralSweep is not null ||
            wall.DraftedSurface is not null || wall.NativeScrewProvenance is not null ||
            cap.Plane is not { } capPlane || far.Plane is not { } farPlane ||
            Math.Abs(capPlane.Normal.Dot(farPlane.Normal)) >= 1 - 1e-6 ||
            wall.Loops is not [var wallLoop] || cap.Loops is not [var capLoop] || far.Loops is not [var farLoop] ||
            body.GetLoop(wallLoop).TrimCount != 4 || body.GetLoop(capLoop).TrimCount != 1 || body.GetLoop(farLoop).TrimCount != 1)
            return false;
        var periodic = new PeriodicSplineSurface3d(wall.Surface);
        var chart = wall.ModeledDomain ?? wall.Surface.ActiveSurfaceBounds;
        if (periodic.IsPeriodicU || !periodic.IsPeriodicV ||
            chart != wall.Surface.ActiveSurfaceBounds || !chart.IsBounded ||
            chart.Width <= 0 || chart.Height <= 0 ||
            !ReadBentRimRingGuide(body.GetLoop(wallLoop).GetTrim(wallUse.TrimIndex), ring.Interval, chart.U.Min, chart.V))
            return false;
        var farRim = body.GetLoop(farLoop).GetTrim(0).Edge;
        if (farRim is not { } farEdge || farEdge == id ||
            body.GetRadialEdgeUses(farEdge) is not [var farA, var farB] ||
            farA.Face == farB.Face || (farA.Face != wallUse.Face && farB.Face != wallUse.Face))
            return false;
        var farWallUse = farA.Face == wallUse.Face ? farA : farB;
        var opposite = body.GetEdge(farEdge);
        if (opposite.StartVertex is not { } farVertex || opposite.EndVertex != farVertex || farVertex == start ||
            !ReadBentRimRingGuide(body.GetLoop(wallLoop).GetTrim(farWallUse.TrimIndex), opposite.Interval, chart.U.Max, chart.V))
            return false;
        var seamId = new BrepEdgeId(3 - id.Index - farEdge.Index);
        var seam = body.GetEdge(seamId);
        if (seam.StartVertex != start || seam.EndVertex != farVertex || seam.MassAttribute is not null ||
            seam.IsNativeBareLine is not null || body.GetRadialEdgeUses(seamId) is not [var s0, var s1] ||
            s0.Face != wallUse.Face || s1.Face != wallUse.Face)
            return false;
        var trims = body.GetLoop(wallLoop);
        var u0 = trims.GetTrim(s0.TrimIndex);
        var u1 = trims.GetTrim(s1.TrimIndex);
        if (u0.IsReversed == u1.IsReversed ||
            !TryReadBentRimSeamGuide(u0, seam.Interval, chart.U, chart.V, out var firstSide) ||
            !TryReadBentRimSeamGuide(u1, seam.Interval, chart.U, chart.V, out var secondSide) ||
            firstSide == secondSide)
            return false;

        var proof = body.Tolerance / 16;
        var boundedRim = BrepCurveGeometry.ToBoundedSpline(ring, proof);
        if (!boundedRim.TryReadOffsetCircle(proof, out var rim, out var sweep) || sweep != Math.Tau ||
            !HomogeneousBSplineCurve.MatchesConic(ring.Curve, rim.Frame, rim.Radius, rim.Radius) ||
            radius >= rim.Radius ||
            rim.Frame.ZAxis.Cross(capPlane.Normal).Length > AngularRoundoff)
            return false;
        site = new(ReadInsertionRail(body, first, start), ReadInsertionRail(body, second, start),
            wallUse.Face, capUse.Face, seamId, farId, farEdge, chart, rim);
        return true;
    }

    private static bool ReadBentRimRingGuide(BrepTrim trim, ParameterInterval clock, double u, ParameterInterval v) =>
        TryReadBentRimAffineTrim(trim.ParameterCurve, clock, out var a, out var b) &&
        a == new Point2d(u, v.Min) && b == new Point2d(u, v.Max);

    private static bool TryReadBentRimSeamGuide(BrepTrim trim, ParameterInterval clock, ParameterInterval u,
        ParameterInterval v, out double side)
    {
        side = 0;
        if (!TryReadBentRimAffineTrim(trim.ParameterCurve, clock, out var a, out var b) ||
            a.X != u.Min || b.X != u.Max || a.Y != b.Y || (a.Y != v.Min && a.Y != v.Max))
            return false;
        side = a.Y;
        return true;
    }

    private static bool TryReadBentRimAffineTrim(ICurve3d curve, ParameterInterval clock, out Point2d a, out Point2d b)
    {
        a = b = default;
        if (curve.DomainStart != clock.Min || curve.DomainEnd != clock.Max || !(clock.Length > 0))
            return false;
        if (curve is not LineSegment3d && !IsAffineSpline(curve))
            return false;
        var first = curve.Evaluate(clock.Min);
        var last = curve.Evaluate(clock.Max, SplineKnotSide.Left);
        a = new(first.X, first.Y);
        b = new(last.X, last.Y);
        return first.Z == 0 && last.Z == 0;

        static bool IsAffineSpline(ICurve3d curve) => curve switch
        {
            BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } => true,
            HomogeneousBSplineCurve2d { Degree: 1, ControlPoints: [var x, var y] } => x.Weight == y.Weight,
            BSplineCurve { Degree: 1, ControlPoints.Length: 2 } s => s.Weights.IsEmpty || s.Weights[0] == s.Weights[1],
            HomogeneousBSplineCurve { Degree: 1, ControlPoints: [var x, var y] } => x.Weight == y.Weight,
            _ => false,
        };
    }

    private static bool TryTrimBentRimWall(Brep body, BentRimSite site, double clock, double axial, BSplineCurve2d rail,
        double budget, CancellationToken cancellationToken, [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        var seam = body.GetEdge(site.Seam);
        var retained = new ParameterInterval(clock, seam.Interval.Max);
        var held = seam with { Interval = retained };
        var face = body.GetFace(site.Wall);
        var loopId = face.Loops[0];
        var loop = body.GetLoop(loopId);
        var seamTrims = new Dictionary<int, ICurve3d>();
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge != site.Seam)
                continue;
            if (!TryReadBentRimSeamGuide(trim, seam.Interval, site.Chart.U, site.Chart.V, out var side))
                return false;
            var pcurve = new BSplineCurve2d(1, [new(axial, side), new(site.Chart.U.Max, side)],
                [retained.Min, retained.Min, retained.Max, retained.Max]);
            if (!BentRimLift(held.Curve, pcurve, face.Surface, retained, budget, cancellationToken))
                return false;
            seamTrims.Add(i, pcurve);
        }
        if (seamTrims.Count != 2)
            return false;
        edit = ReplaceBentRimLoops(body, site.Wall, site.First.Use.Edge, rail, site.Seam, held, seamTrims);
        return true;
    }

    private static RingSideEdit ReplaceBentRimLoops(Brep body, BrepFaceId id, BrepEdgeId source, ICurve3d replacement,
        BrepEdgeId? seam, BrepEdge continued, Dictionary<int, ICurve3d>? seamTrims)
    {
        var face = body.GetFace(id);
        var loopId = face.Loops[0];
        var loop = body.GetLoop(loopId);
        var result = new BrepTrim[loop.TrimCount];
        for (var index = 0; index < result.Length; index++)
        {
            var trim = loop.GetTrim(index);
            result[index] = trim.Edge == source ? trim with { ParameterCurve = replacement } :
                seamTrims?.GetValueOrDefault(index) is { } clipped ? trim with { ParameterCurve = clipped } : trim;
        }
        return new(face, new() { [loopId] = result }, seam, continued);
    }

    private static bool RestoreBentRimZones(Brep source, BrepEdgeId selected, BentRimSite site, Brep inserted,
        [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var vertices = inserted.Vertices.ToArray();
        var edges = inserted.Edges.ToArray();
        var anchor = site.First.Vertex;
        var sourceEdge = source.GetEdge(selected);
        var sourceVertex = source.GetVertex(anchor);
        if (edges[selected.Index].StartVertex != anchor || edges[selected.Index].EndVertex != anchor)
            return false;
        edges[selected.Index] = edges[selected.Index] with { Tolerance = sourceEdge.Tolerance };
        vertices[anchor.Index] = vertices[anchor.Index] with { Tolerance = sourceVertex.Tolerance };
        result = new Brep(vertices, edges, inserted.Loops.ToArray(), inserted.Faces.ToArray(), inserted.Shells.ToArray(),
            inserted.Regions.ToArray(), tolerance: source.Tolerance);
        return true;
    }

    private static bool BentRimLift(ICurve3d source, ICurve3d parameters, BSplineSurface target, ParameterInterval range,
        double limit, CancellationToken token) =>
        source.TryBoundLiftGap(parameters, target, out var bound, range, limit / 64, limit, token) && bound <= limit;

    private static bool TryBentRimPointGap(Point3d first, Point3d second, double within) =>
        (new RoundedVector3d(first) - new RoundedVector3d(second)).Length().High <= within;
}
