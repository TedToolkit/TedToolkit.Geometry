// Adapts the cylinder and rail-trimming paths in SolidCore's blend/fillet_solver/p2.rs,
// blend/fillet_geom/p5.rs, and blend/fillet_executive/session/insertion. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A diagnosed refusal of a straight open-edge chamfer.</summary>
public abstract record BrepOpenChamferRefusal
{
    private BrepOpenChamferRefusal() { }

    /// <summary>The requested cut would sever a proved solid bridge.</summary>
    /// <param name="Details">The original edge and verified setback that keeps the bridge.</param>
    public sealed record CutsThePart(BrepChamferCutsThePartRefusal Details) : BrepOpenChamferRefusal;

    /// <summary>The requested rail extends beyond an original rectangular wall of an open sheet.</summary>
    /// <param name="Edge">The selected ruling.</param>
    /// <param name="Support">The narrower incident wall, or its first radial use when both walls have the same width.</param>
    /// <param name="Boundary">The opposite ruling that gives the wall its width.</param>
    /// <param name="SupportWidth">The transverse width of the original wall in model units.</param>
    /// <param name="RetrySetback">A smaller setback proved to build on the original body, when available.</param>
    public sealed record RailLeavesFace(BrepEdgeId Edge, BrepFaceId Support, BrepEdgeId Boundary, double SupportWidth,
        double? RetrySetback) : BrepOpenChamferRefusal;
}

public static partial class ExactRoundBuilder
{
    /// <summary>Replaces an open sharp edge with a constant-radius round.</summary>
    /// <param name="body">The source solid or two-face orthogonal strip.</param>
    /// <param name="edge">The open edge shared by two distinct support faces.</param>
    /// <param name="radius">The finite positive rolling-ball radius in model units.</param>
    /// <param name="rounded">The solid or open sheet with the inserted round on success.</param>
    /// <param name="roundFace">The first face of the inserted round in the result.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the cut and the retained trims.</param>
    /// <returns>True when the round fits its two supports and any required end cuts fit the original boundary.</returns>
    /// <remarks>On a solid, both endpoints are three-edge vertices. A sheet with two orthogonal axis-aligned planar walls
    /// can round their shared ruling where both rails fit. Its ends remain open.
    /// The ordinary straight-edge solid construction uses planar supports and planar, cylindrical, or conical end faces.
    /// A tangent end on a cylinder or cone requires two adjoining isocurves in its chart.
    /// A transverse conical end requires one cut joining the two adjacent boundary edges.
    /// An orthogonal concave circular edge has one planar and one cylindrical support. Its planar end faces can
    /// be tangent to the cylinder or pass through its axis, and the guide can lie on a cylindrical inner loop.
    /// A straight edge along a cylinder ruling can round into a plane, extending an adjacent planar cap
    /// along a circular section of the cylinder when the rail projects outside the cap.
    /// A convex round across the top of a straight stepped prism can end on the riser beyond its short side.
    /// A round can change supports at one tangent crossing. A straight round between planes or guide-parallel circular cylinders
    /// can also continue onto neighboring supports along its full length. Planar end faces can extend to meet an exterior round section.
    /// The cut must stay within the resulting support faces and clear unrelated faces.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, radius, or tolerance is invalid.</exception>
    public static bool TryInsertOpenRound(Brep body, BrepEdgeId edge, double radius,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (TryInsertShallowPlanarPrismRound(body, new(edge, radius), tolerance, default, out rounded, out roundFace, out var refusal))
            return true;
        if (refusal.HasValue)
            return false;
        return TryInsertOpenBlend(body, edge, radius, nameof(radius), chamfer: false, out rounded, out roundFace, tolerance) ||
            TryRoundPlanarStepEndOverflow(body, edge, radius, tolerance, out rounded, out roundFace) ||
            TryRoundPlanarPocketHoleEndOverflow(body, edge, radius, tolerance, out rounded, out roundFace) ||
            TryRoundDPrismArcEnd(body, edge, radius, tolerance, out rounded, out roundFace) ||
            TryRoundPlanarNotchChordStock(body, edge, radius, tolerance, default, out rounded, out roundFace) ||
            TryRoundShortRibTop(body, new(edge, radius), tolerance, default, out rounded, out roundFace) ||
            TryRoundRevolvedWedge(body, new(edge, radius), tolerance, default, out rounded, out roundFace) ||
            TryRoundThreeEdgeStairFirst(body, new(edge, radius), tolerance, default, out rounded, out roundFace);
    }

    /// <summary>Replaces an open sharp edge with a chamfer of equal setbacks on its two supports.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edge">The open edge shared by two distinct support faces.</param>
    /// <param name="setback">The finite positive setback along either support in the section normal to the edge.</param>
    /// <param name="chamfered">The solid with the inserted chamfer on success.</param>
    /// <param name="chamferFace">The face ID of the chamfer in the result.</param>
    /// <param name="tolerance">The finite positive model distance used to verify the cuts and adjoining trims.</param>
    /// <returns>True when both rails and cuts fit in the solid's boundary.</returns>
    /// <remarks>A straight edge uses a planar chamfer. An orthogonal concave circular edge between a plane and
    /// cylinder with tangent planar ends uses a conical chamfer. Each endpoint has three incident edges.
    /// A chamfer can continue to the back of an axis-aligned rectangular through-slot while keeping a bridge above it.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, setback, or tolerance is invalid.</exception>
    public static bool TryInsertOpenChamfer(Brep body, BrepEdgeId edge, double setback,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, double tolerance = 1e-8) =>
        TryInsertOpenChamferCore(body, edge, setback, reportFit: false, out chamfered, out chamferFace, out _, tolerance, default);

    /// <summary>Chamfers one open edge and reports a verified setback when the requested cut would separate a bridge.</summary>
    /// <param name="body">The source closed solid.</param>
    /// <param name="edge">The selected edge in the source.</param>
    /// <param name="setback">The finite positive setback on each support in model units.</param>
    /// <param name="chamfered">The resulting solid on success, otherwise <see langword="null"/>.</param>
    /// <param name="chamferFace">The new chamfer face on success.</param>
    /// <param name="refusal">The cut-through refusal and verified retry setback for a proved bridge, otherwise null.</param>
    /// <param name="tolerance">The finite positive model distance used to verify cuts and adjoining trims.</param>
    /// <param name="cancellationToken">Cancels preparation, construction and verification.</param>
    /// <returns>True when both rails and cuts fit in the solid's boundary.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, setback, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryInsertOpenChamfer(Brep body, BrepEdgeId edge, double setback,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, out BrepChamferCutsThePartRefusal? refusal,
        double tolerance = 1e-8, CancellationToken cancellationToken = default) =>
        TryInsertOpenChamferCore(body, edge, setback, reportFit: true, out chamfered, out chamferFace, out refusal,
            tolerance, cancellationToken);

    /// <summary>Chamfers one open edge and reports a proved geometric refusal.</summary>
    /// <param name="body">The source manifold solid or qualifying open sheet.</param>
    /// <param name="edge">The selected edge in the source body.</param>
    /// <param name="setback">The finite positive distance along both incident supports.</param>
    /// <param name="chamfered">The resulting body on success.</param>
    /// <param name="chamferFace">The new bevel face on success.</param>
    /// <param name="refusal">The geometric refusal when it can be proved.</param>
    /// <param name="tolerance">The positive finite model distance used to verify construction.</param>
    /// <param name="cancellationToken">Cancels construction and verification.</param>
    /// <returns>True when the chamfer builds.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge, setback, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryInsertOpenChamferWithRefusal(Brep body, BrepEdgeId edge, double setback,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, out BrepOpenChamferRefusal? refusal,
        double tolerance = 1e-8, CancellationToken cancellationToken = default)
    {
        refusal = null;
        if (TryInsertOpenChamfer(body, edge, setback, out chamfered, out chamferFace, out var bridge, tolerance, cancellationToken))
            return true;
        refusal = bridge is { } details ? new BrepOpenChamferRefusal.CutsThePart(details) :
            body.ReadOpenSheetChamferWidthRefusal(edge, setback, tolerance, cancellationToken);
        return false;
    }

    private static bool TryInsertOpenChamferCore(Brep body, BrepEdgeId edge, double setback, bool reportFit,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, out BrepChamferCutsThePartRefusal? refusal,
        double tolerance, CancellationToken cancellationToken)
    {
        chamferFace = default;
        refusal = null;
        if (TryInsertOpenBlends(body, [edge], nameof(edge), setback, nameof(setback), chamfer: true,
                out chamfered, out var faces, tolerance, cancellationToken))
        {
            chamferFace = faces[0];
            return true;
        }

        if (!(setback > tolerance && body.IsManifoldSolid))
            return false;
        if (body.TryChamferBridgeOverOpening(edge, setback, tolerance, reportFit, cancellationToken,
                out chamfered, out chamferFace, out refusal))
            return true;
        if (refusal is not null)
            return false;
        if (TryChamferPlanarNotchRim(body, edge, setback, tolerance, cancellationToken, out chamfered, out chamferFace))
            return true;
        try
        {
            if (!TryInsertConvexCircularRimChamfer(body, edge, setback, tolerance, cancellationToken, out chamfered) &&
                !TryInsertWallConeChamfer(body, edge, setback, tolerance, cancellationToken, out chamfered))
                return false;
            chamferFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            chamfered = null;
            return false;
        }
    }

    internal static bool TryInsertSelectedPlanarEndedRound(Brep body, BrepEdgeRound round, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace,
        out BrepRoundTooSmallRefusal? refusal)
    {
        cancellationToken.ThrowIfCancellationRequested();
        roundFace = default;
        if (!TryInsertOpenBlendCore(body, round.Edge, round.Radius, chamfer: false, out rounded, tolerance,
                certifyPlanarSelection: true, out refusal, cancellationToken))
            return false;

        roundFace = new(body.Faces.Length);
        return true;
    }

    private static bool TryInsertOpenBlendCore(Brep body, BrepEdgeId edge, double size, bool chamfer,
        [NotNullWhen(true)] out Brep? rounded, double tolerance) =>
        TryInsertOpenBlendCore(body, edge, size, chamfer, out rounded, tolerance, certifyPlanarSelection: false, out _, default);

    private static bool TryInsertOpenBlendCore(Brep body, BrepEdgeId edge, double size, bool chamfer,
        [NotNullWhen(true)] out Brep? rounded, double tolerance, bool certifyPlanarSelection,
        out BrepRoundTooSmallRefusal? refusal, CancellationToken cancellationToken, NamedStraightChamfer? namedChamfer = null)
    {
        rounded = null;
        refusal = null;
        var source = body.GetEdge(edge);
        if (source.StartVertex is not { } start || source.EndVertex is not { } end || start == end)
            return false;
        try
        {
            var origin = body.GetVertex(start).Point;
            var last = body.GetVertex(end).Point;
            if (!FollowsBoxSegment(source, origin, last, tolerance))
                return namedChamfer is null && !certifyPlanarSelection && TryInsertOpenCircularBlend(body, edge, start, end, size, chamfer, tolerance, out rounded);
            if (!last.OffsetFrom(origin).TryNormalizeDirection(out var axis))
                return false;
            if (!TryReadTaperFaces(body, tolerance, out var faces))
                return namedChamfer is null && !certifyPlanarSelection && TryInsertStraightBlendAtCurvedEnds(body, edge, start, end, axis, size, chamfer, tolerance, out rounded);
            if (certifyPlanarSelection && faces.Any(face => body.GetFace(face.Id) is not
                { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null }))
                return false;
            var adjacent = faces.Where(face => face.Uses.Any(use => use.Edge == edge)).ToArray();
            if (adjacent.Length != 2)
                return false;
            var (first, second) = (adjacent[0], adjacent[1]);
            if (!TryReadPlanarRoundCap(body, faces, first, second, edge, start, out var capStart) ||
                !TryReadPlanarRoundCap(body, faces, first, second, edge, end, out var capEnd) || capStart.Face.Id == capEnd.Face.Id)
                return false;
            var startOrientation = axis.Dot(capStart.Face.Inward);
            var endOrientation = -axis.Dot(capEnd.Face.Inward);
            if (Math.Abs(startOrientation) <= AngularRoundoff || Math.Abs(endOrientation) <= AngularRoundoff)
                return false;

            var side = ReadOpenRoundSide(first, second, capStart.FirstEnd, capStart.SecondEnd, origin);
            if (side == 0 || ReadOpenRoundSide(first, second, capEnd.FirstEnd, capEnd.SecondEnd, last) != side)
                return false;

            if (namedChamfer is { } named &&
                (side != 1 || named.FirstSupport != first.Id && named.FirstSupport != second.Id ||
                 Math.Abs(first.Inward.Dot(second.Inward)) > AngularRoundoff ||
                 startOrientation < 1 - AngularRoundoff || endOrientation < 1 - AngularRoundoff))
                return false;

            var clipAuthoredClocks = false;
            if (certifyPlanarSelection)
            {
                if (startOrientation < 1 - AngularRoundoff || endOrientation < 1 - AngularRoundoff)
                    return false;
                if (side == 1)
                {
                    if (!CanRewriteSelectedPlanarRoundEnds(body, source, start, end, capStart, capEnd))
                        return false;
                }
                else
                {
                    clipAuthoredClocks = CanRoundInnerLPrism(body, edge, start, end, faces, capStart, capEnd, axis, tolerance,
                        cancellationToken);
                    if (!clipAuthoredClocks)
                        return false;
                }
                if (!TryReadPlanarRoundResolution(body, new(edge, size), requireTrimProof: true, cancellationToken, out refusal) ||
                    refusal.HasValue || !(size > tolerance))
                    return false;
            }

            return TryCompletePlanarOpenBlend(body, edge, start, end, faces, first, second, capStart, capEnd, axis, side, size,
                chamfer, tolerance, certifyPlanarSelection || namedChamfer.HasValue, clipAuthoredClocks, cancellationToken,
                out rounded, namedChamfer);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool TryCompletePlanarOpenBlend(Brep body, BrepEdgeId edge, BrepVertexId start, BrepVertexId end,
        PlanarTaperFace[] faces, PlanarTaperFace first, PlanarTaperFace second, PlanarTaperCap capStart, PlanarTaperCap capEnd,
        Vector3d axis, int side, double size, bool chamfer, double tolerance, bool preserveShortenedForms, bool clipAuthoredClocks,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, NamedStraightChamfer? namedChamfer = null)
    {
        rounded = null;
        cancellationToken.ThrowIfCancellationRequested();
        var origin = body.GetVertex(start).Point;
        var last = body.GetVertex(end).Point;
        if (!TryBuildStraightBlendSection(first, second, origin, last, axis, side, size, chamfer, tolerance, out var section, out var label, namedChamfer))
            return false;
        // A cap facing the other way exchanges which side of its original corner is retained.
        var startCorner = side * axis.Dot(capStart.Face.Inward) > 0 ? BrepFacePointLocation.Interior : BrepFacePointLocation.Outside;
        var endCorner = -side * axis.Dot(capEnd.Face.Inward) > 0 ? BrepFacePointLocation.Interior : BrepFacePointLocation.Outside;
        var firstCut = CutOpenRoundEnd(section, axis, capStart, origin);
        var lastCut = CutOpenRoundEnd(section, axis, capEnd, last);
        if (!FitsOpenRoundEnd(body, capStart, origin, firstCut, startCorner, tolerance) ||
            !FitsOpenRoundEnd(body, capEnd, last, lastCut, endCorner, tolerance))
            return false;

        // Both cap arcs are affine projections of the same rational section.
        // The end-to-end separation is positive over the whole section if it is positive at its controls.
        var columns = section.ControlPoints.Length;
        for (var i = 0; i < columns; i++)
            if (!(lastCut.ControlPoints[i].OffsetFrom(firstCut.ControlPoints[i]).Dot(axis) > tolerance))
                return false;
        var surface = new BSplineSurface(1, section.Degree, [.. firstCut.ControlPoints, .. lastCut.ControlPoints],
            [0, 0, 1, 1], section.Knots, [.. section.Weights, .. section.Weights]);
        var firstRail = surface.CreateIsoCurveAtV(surface.DomainV.Start);
        var secondRail = surface.CreateIsoCurveAtV(surface.DomainV.End);
        cancellationToken.ThrowIfCancellationRequested();
        if (!FitsOpenRail(body, first, firstRail, capStart.FirstEdge, capEnd.FirstEdge, tolerance) ||
            !FitsOpenRail(body, second, secondRail, capStart.SecondEdge, capEnd.SecondEdge, tolerance) ||
            (label is CylinderFaceLabel cylindrical && !surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylindrical.Frame, cylindrical.Radius))) ||
            !ClearsPlanarFaces(faces, first, second, capStart, capEnd, surface, tolerance, body) ||
            !TryAssembleOpenRound(body, edge, start, end, first, second, capStart, capEnd, surface, label, out var candidate,
                preserveShortenedForms, clipAuthoredClocks) ||
            clipAuthoredClocks && !CertifyInnerLPrismRound(body, candidate, edge, capStart, capEnd, tolerance, cancellationToken))
            return false;
        rounded = candidate;
        return true;
    }

    private static bool CanRewriteSelectedPlanarRoundEnds(Brep body, BrepEdge source, BrepVertexId start, BrepVertexId end,
        PlanarTaperCap first, PlanarTaperCap second) =>
        source is { MassAttribute: null, Tolerance: 0, RayTraversalIsReversed: false, IsNativeBareLine: null } &&
        body.GetVertex(start) is { MassAttribute: null, Tolerance: 0 } &&
        body.GetVertex(end) is { MassAttribute: null, Tolerance: 0 } &&
        CanShortenPlanarRoundEndEdge(body, first.FirstEdge) && CanShortenPlanarRoundEndEdge(body, first.SecondEdge) &&
        CanShortenPlanarRoundEndEdge(body, second.FirstEdge) && CanShortenPlanarRoundEndEdge(body, second.SecondEdge);

    private static bool CanShortenPlanarRoundEndEdge(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        var uses = body.GetRadialEdgeUses(id);
        if (edge.CurveLabel is not null || edge.IsNativeBareLine.HasValue ||
            edge.Interval is not { Min: 0, Max: 1 } || !IsUnitPlanarRoundEndForm(edge.Curve) ||
            uses.Length != 2 || uses[0].Face == uses[1].Face)
            return false;

        foreach (var use in uses)
        {
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != id || !IsUnitPlanarRoundEndForm(trim.ParameterCurve))
                return false;
        }
        return true;
    }

    private static bool IsUnitPlanarRoundEndForm(ICurve3d? curve) =>
        curve is LineSegment3d ||
        curve is BSplineCurve { Degree: 1, Weights.IsEmpty: true } spline && spline.Knots is [0, 0, 1, 1];

    private static bool TryBuildStraightBlendSection(PlanarTaperFace first, PlanarTaperFace second, Point3d origin,
        Point3d last, Vector3d axis, int side, double size, bool chamfer, double tolerance,
        [NotNullWhen(true)] out BSplineCurve? section, out CylinderFaceLabel? label, NamedStraightChamfer? namedChamfer = null)
    {
        section = null;
        label = null;
        if (!chamfer)
        {
            if (!TryCreateStraightRound(PlaneForOpenRound(first, side, size), PlaneForOpenRound(second, side, size),
                    origin, last, out var round, tolerance))
                return false;
            section = round.Surface.CreateIsoCurveAtU(round.Surface.DomainU.Start);
            label = new(round.Cylinder.Frame, round.Cylinder.Radius);
            return true;
        }

        if (!first.Inward.Cross(axis).TryNormalizeDirection(out var a) ||
            !second.Inward.Cross(axis).TryNormalizeDirection(out var b))
            return false;
        var towardFirst = a.Dot(second.Inward);
        var towardSecond = b.Dot(first.Inward);
        if (Math.Abs(towardFirst) <= AngularRoundoff || Math.Abs(towardSecond) <= AngularRoundoff)
            return false;
        var firstDistance = size;
        var secondDistance = size;
        if (namedChamfer is { } named)
            (firstDistance, secondDistance) = named.FirstSupport == first.Id
                ? (named.FirstSetback, named.SecondSetback)
                : (named.SecondSetback, named.FirstSetback);
        var p = origin.Along(a, Math.CopySign(firstDistance, side * towardFirst));
        var q = origin.Along(b, Math.CopySign(secondDistance, side * towardSecond));
        if (q.OffsetFrom(p).Length <= tolerance)
            return false;
        section = new LineSegment3d(p, q).ToBSplineCurve();
        return true;
    }

    private static RollingBallSupport PlaneForOpenRound(PlanarTaperFace face, int side, double radius)
    {
        var frame = face.Chart.Frame;
        var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
        return new(plane, Math.CopySign(radius, side * frame.ZAxis.Dot(face.Inward)));
    }

    private static int ReadOpenRoundSide(PlanarTaperFace first, PlanarTaperFace second, Point3d firstEnd, Point3d secondEnd, Point3d vertex)
    {
        if (!firstEnd.OffsetFrom(vertex).TryNormalizeDirection(out var a) ||
            !secondEnd.OffsetFrom(vertex).TryNormalizeDirection(out var b))
            return 0;
        var firstCrossing = a.Dot(second.Inward);
        var secondCrossing = b.Dot(first.Inward);
        return firstCrossing > AngularRoundoff && secondCrossing > AngularRoundoff ? 1 :
            firstCrossing < -AngularRoundoff && secondCrossing < -AngularRoundoff ? -1 : 0;
    }

    private static BSplineCurve CutOpenRoundEnd(BSplineCurve circle, Vector3d axis, PlanarTaperCap cap, Point3d vertex)
    {
        var normal = cap.Face.Inward;
        var cosine = axis.Dot(normal);
        var controls = circle.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var station = vertex.OffsetFrom(controls[i]).Dot(normal) / cosine;
            controls[i] = controls[i].Along(axis, station);
        }
        return new(circle.Degree, controls, circle.Knots, circle.Weights);
    }

    private static bool FitsOpenRoundEnd(Brep body, PlanarTaperCap cap, Point3d vertex, BSplineCurve cut,
        BrepFacePointLocation corner, double tolerance)
    {
        var first = cut.ControlPoints[0];
        var second = cut.ControlPoints[^1];
        return IsOnSegment(first, vertex, cap.FirstEnd, tolerance) && IsOnSegment(second, vertex, cap.SecondEnd, tolerance) &&
            FitsPlanarEndCut(body, cap.Face, vertex, first, second, cut, tolerance, corner);
    }

    private static bool FitsOpenRail(Brep body, PlanarTaperFace face, BSplineCurve rail, BrepEdgeId startCapEdge,
        BrepEdgeId endCapEdge, double tolerance)
    {
        foreach (var point in rail.ControlPoints)
            if (Math.Abs(face.Chart.Frame.ToLocal(point).Z) > tolerance)
                return false;
        var segment = new LineSegment3d(rail.ControlPoints[0], rail.ControlPoints[^1]);
        var midpoint = face.Chart.ParametersOf(segment.Evaluate(.5));
        if (body.ClassifyFaceUv(face.Id, midpoint, tolerance).Location != BrepFacePointLocation.Interior)
            return false;
        Span<Point3d> contacts = stackalloc Point3d[2];
        for (var i = 0; i < face.Uses.Length; i++)
        {
            // A transverse cap edge meets the new rail at its verified end point.
            var id = face.Uses[i].Edge;
            if (id == startCapEdge || id == endCapEdge)
                continue;
            var edge = body.GetEdge(id);
            var a = face.Corners[i];
            var b = face.Corners[(i + 1) % face.Corners.Length];
            var reversed = face.Uses[i].IsReversed;
            if (!FollowsBoxSegment(edge, reversed ? b : a, reversed ? a : b, tolerance))
            {
                if (new Bounds3d(segment.Start, segment.End).MinimumDistanceTo(
                        BrepCurveGeometry.GetBounds(edge, tight: false, Bounds3d.Empty)) <= tolerance)
                    return false;
                continue;
            }
            var boundary = new LineSegment3d(a, b);
            if (segment.Intersect(boundary, contacts, tolerance) != 0)
                return false;
        }
        return true;
    }

    private static bool ClearsPlanarFaces(PlanarTaperFace[] faces, PlanarTaperFace first, PlanarTaperFace second,
        PlanarTaperCap a, PlanarTaperCap b, BSplineSurface round, double tolerance, Brep? host = null)
    {
        var hull = round.GetControlNetBounds();
        var hasProjection = OpenBlendProjection.TryCreate(round, out var projection);
        var projectedRound = hasProjection ? projection.OfSurface(round) : default;
        foreach (var face in faces)
        {
            if (face.Id == first.Id || face.Id == second.Id || face.Id == a.Face.Id || face.Id == b.Face.Id)
                continue;
            var bounds = Bounds3d.Empty;
            foreach (var corner in face.Corners)
                bounds = bounds.Include(corner);
            if (hull.MinimumDistanceTo(bounds) > tolerance)
                continue;
            var low = double.PositiveInfinity;
            var high = double.NegativeInfinity;
            foreach (var control in round.ControlPoints)
            {
                var distance = control.OffsetFrom(face.Chart.Frame.Origin).Dot(face.Inward);
                low = Math.Min(low, distance);
                high = Math.Max(high, distance);
            }
            if (low <= tolerance && high >= -tolerance &&
                (host is null || !hasProjection ||
                    !OpenBlendProjection.HasGap(projectedRound, projection.OfBoundary(host, face), 2 * tolerance)))
                return false;
        }
        return true;
    }

}
