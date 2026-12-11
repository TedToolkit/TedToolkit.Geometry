// Adapts closed circular fillet insertion in SolidCore's blend/fillet_executive/session/insertion and fillet_geom/p5.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Replaces one sharp circular edge of a closed solid with a constant-radius round.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edge">A closed circular edge shared by two distinct coaxial supports.</param>
    /// <param name="radius">The positive finite radius in model units.</param>
    /// <param name="rounded">The new solid with both neighboring faces trimmed to the round rails.</param>
    /// <param name="roundFace">The face ID of the inserted round in the result.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for matching the trims and seams.</param>
    /// <returns>True when the circular round fits between the incident faces and yields a manifold solid.</returns>
    /// <remarks>Supports affine plane faces and full-turn supports with a separable meridian chart.
    /// Each seam attached to the removed vertex must belong to one of the two incident faces.
    /// The rail must clear other planar trims, and the round's meridian enclosure must clear unrelated faces.
    /// On a proved complete cylinder with affine spline disk caps, a radius-matched upper round replaces the disk with a hemisphere.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, radius, or tolerance is invalid.</exception>
    public static bool TryInsertCircularRound(Brep body, BrepEdgeId edge, double radius,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, double tolerance = 1e-8) =>
        TryInsertRing(body, edge, radius, tolerance, allowSplineRound: false, out rounded, out roundFace);

    /// <summary>Replaces one sharp closed edge of a solid with a constant-radius rolling-ball round.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edge">The closed edge shared by the two supports.</param>
    /// <param name="radius">The positive finite rolling radius in model units.</param>
    /// <param name="maximumDeviation">The positive finite model-space bound for the round's spline form and shared trim lifts.</param>
    /// <param name="rounded">The new solid on success. The source remains available for reuse.</param>
    /// <param name="roundFace">The inserted face ID in the result.</param>
    /// <returns>True when the round and the adjoining trims fit and can be assembled into a manifold solid.</returns>
    /// <remarks>Supports coaxial circular rims, full rims between an affine plane and a perpendicular spline extrusion,
    /// and supported bent tube ends with a single periodic spline wall and two planar caps. The cut on the extrusion
    /// follows an isocurve. A bent tube cut keeps its wall chart and moves the seam on the new round.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, radius, or deviation is invalid.</exception>
    public static bool TryInsertClosedRound(Brep body, BrepEdgeId edge, double radius, double maximumDeviation,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace) =>
        TryInsertRing(body, edge, radius, maximumDeviation, allowSplineRound: true, out rounded, out roundFace);

    private static bool TryInsertRing(Brep body, BrepEdgeId edge, double radius, double tolerance, bool allowSplineRound,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(allowSplineRound ? "maximumDeviation" : nameof(tolerance));
        rounded = null;
        roundFace = default;
        var source = body.GetEdge(edge);
        if (!body.IsManifoldSolid || source.StartVertex is not { } vertex || source.EndVertex != vertex)
            return false;
        try
        {
            if (TryRoundPrimitiveCylinderRim(body, edge, radius, tolerance, out rounded, out roundFace))
                return true;
            var contactTolerance = Math.Max(double.Epsilon, tolerance / 16);
            if (allowSplineRound)
                contactTolerance = Math.Min(contactTolerance, 1e-9);
            if (!body.TryTraceRollingBallSpine(edge, radius, out var spine, contactTolerance) ||
                !spine.IsClosed || !spine.TryEvaluate(source.Interval.Midpoint, out var contact))
                return false;
            var radial = body.GetRadialEdgeUses(edge);
            var first = ReadInsertionRail(body, radial[0], vertex);
            var second = ReadInsertionRail(body, radial[1], vertex);
            var toroidal = spine.TryCreateToroidalRoundSheet(source.Interval, tolerance, out var sheet);
            var splineSupports = default(SplineRingSupports);
            if (!toroidal)
            {
                if (!allowSplineRound)
                    return false;
                if (!TryReadSplineRingSupports(body, first, second, out splineSupports))
                    return TryInsertBentTubeRim(body, edge, radius, tolerance, default, out rounded, out roundFace, spine);
                if (!spine.TryCreateRoundSheet(tolerance, out sheet, source.Interval))
                    return false;
            }
            var round = sheet!.Faces[0];
            if (!TryTrimInsertionSide(body, first, sheet.Edges[0], contact.FirstParameters, tolerance, !toroidal, out var a) ||
                !TryTrimInsertionSide(body, second, sheet.Edges[1], contact.SecondParameters, tolerance, !toroidal, out var b) ||
                !(toroidal ? HasRingInsertionClearance(body, first.Face, second.Face, round.Surface, ((TorusFaceLabel)round.SurfaceLabel!).Frame, tolerance) :
                    HasSplineRingClearance(body, first.Face, second.Face, splineSupports, a, b, sheet, tolerance)))
                return false;

            if (!TryFinishRingInsertion(body, first, second, a, b, sheet, out var candidate) ||
                (!toroidal && !CheckSplineRingCapLoops(candidate, splineSupports.FirstIsCap ? first.Face : second.Face,
                    splineSupports.FirstIsCap ? first.Use.Edge : new(body.Edges.Length))))
                return false;
            var conicalContact = UsesRetainedConicalRingEdit(a) || UsesRetainedConicalRingEdit(b) ||
                toroidal && HasCompleteFrustumRimContactGap(body, candidate, vertex, a.Seam, b.Seam, tolerance);
            if (!(conicalContact
                ? TryCompleteRetainedConicalRing(body, candidate, edge, vertex, tolerance, out rounded)
                : TryCoverRetainedCylinderRingJunctions(body, candidate, vertex, a, b, tolerance, out rounded)))
                return false;
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (NotSupportedException)
        {
            return false;
        }
    }

    private static bool HasCompleteFrustumRimContactGap(Brep source, Brep candidate, BrepVertexId anchor,
        BrepEdgeId? firstSeam, BrepEdgeId? secondSeam, double tolerance)
    {
        var retainedRib = IsRestoredShortRibMeeting(source);
        if (!retainedRib && (source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length) != (3, 3, 2, 3) ||
            firstSeam.HasValue == secondSeam.HasValue || (firstSeam ?? secondSeam) is not { } seam ||
            source.GetRadialEdgeUses(seam) is not [var a, var b] || a.Face != b.Face || a.IsUpper == b.IsUpper)
            return false;

        var added = new BrepVertexId(source.Vertices.Length);
        var edge = candidate.GetEdge(seam);
        var gap = candidate.CheckEdgeGeometry(seam).Issues;
        if (!(gap == BrepEdgeGeometryIssues.StartVertexGap && (edge.StartVertex == anchor || edge.StartVertex == added) ||
            gap == BrepEdgeGeometryIssues.EndVertexGap && (edge.EndVertex == anchor || edge.EndVertex == added)))
            return false;

        if (retainedRib)
            return HasRetainedShortRibOpening(source, candidate, a.Face, anchor, tolerance);

        var wall = source.GetFace(a.Face);
        if (wall.Loops is not [var outer] || source.GetLoop(outer).TrimCount != 4 ||
            wall.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
            wall.Surface.RecognizeAnalyticSupport(tolerance) is not ConeSurface3d)
            return false;
        for (var i = 0; i < source.Faces.Length; i++)
        {
            var cap = source.Faces[i];
            if (i != a.Face.Index && (cap.Loops is not [var rim] || source.GetLoop(rim).TrimCount != 1 ||
                !AffineSurfaceChart.TryCreate(cap.Surface, out _)))
                return false;
        }
        return source.CheckBrep(BrepValidationLevel.Full).IsValid && source.CheckOutwardSolid().IsOutward;
    }

    private static bool TryFinishRingInsertion(Brep body, RingRail first, RingRail second, RingSideEdit a, RingSideEdit b,
        Brep sheet, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var vertex = first.Vertex;
        // Replacing the old ring splits its seam vertex into one vertex per rail.
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var existing = body.Edges[i];
            var id = new BrepEdgeId(i);
            if ((existing.StartVertex == vertex || existing.EndVertex == vertex) && id != first.Use.Edge && id != a.Seam && id != b.Seam)
                return false;
        }
        foreach (var loop in body.Loops)
        {
            if (loop.Vertex == vertex)
                return false;
            for (var i = 0; i < loop.TrimCount; i++)
                if (loop.GetTrim(i).SingularVertex == vertex)
                    return false;
        }
        return TryAssembleRingInsertion(body, first, second, a, b, sheet, out result);
    }

    private static RingRail ReadInsertionRail(Brep body, BrepEdgeUseReference use, BrepVertexId vertex)
    {
        var trim = body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        return new(new(trim.Edge!.Value, trim.IsReversed, trim.ParameterCurve), use.Face, vertex);
    }

    private static bool TryTrimInsertionSide(Brep body, RingRail original, BrepEdge rail,
        Point2d contact, double tolerance, bool splineRound, [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        var face = body.GetFace(original.Face);
        var vertex = original.Vertex;
        BrepEdgeId? seam = null;
        foreach (var loopId in face.Loops)
        {
            var loop = body.GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } id || id == original.Use.Edge)
                    continue;
                var edge = body.GetEdge(id);
                if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                    continue;
                if (seam is { } existing && id != existing || edge.StartVertex is null || edge.EndVertex is null ||
                    edge.StartVertex == edge.EndVertex)
                    return false;
                var uses = body.GetRadialEdgeUses(id);
                if (uses.Length != 2 || uses[0].Face != original.Face || uses[1].Face != original.Face)
                    return false;
                seam = id;
            }
        }

        if (seam is null && AffineSurfaceChart.TryCreate(face.Surface, out var affine))
        {
            var fits = splineRound ? SplinePlanarRailFits(body, original.Face, rail, affine, tolerance) :
                PlanarRailFits(body, original.Face, original.Use.Edge, rail, affine, tolerance);
            return fits &&
                TryMakePlanarRingSide(body, face, original, rail, false, tolerance, out edit);
        }
        return TryTrimIsoRingSide(body, face, original, seam, rail, contact, tolerance, splineRound, out edit);
    }

    private static bool TryTrimIsoRingSide(Brep body, BrepFace face, RingRail original, BrepEdgeId? seam, BrepEdge rail,
        Point2d contact, double tolerance, bool splineRound, [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        var start = AtFraction(original.Use.ParameterCurve, 0);
        var end = AtFraction(original.Use.ParameterCurve, 1);
        var swapped = Math.Abs(end.Y - start.Y) > Math.Abs(end.X - start.X);
        var surface = swapped ? face.Surface.SwapUV() : face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var previous = Across(start);
        var target = swapped ? contact.X : contact.Y;
        var parameterSlack = 1e-11 * domain.Height;
        if (domain.Height <= 0 || !(target > domain.V.Min + parameterSlack && target < domain.V.Max - parameterSlack) ||
            Math.Abs(Across(end) - previous) > parameterSlack ||
            Math.Abs(Math.Abs(Along(start) - Along(end)) - domain.Width) > 1e-11 * domain.Width ||
            !domain.U.Contains(Along(start), 1e-11 * domain.Width) || !domain.U.Contains(Along(end), 1e-11 * domain.Width))
            return false;
        ParameterInterval retained;
        if (Math.Abs(previous - domain.V.Min) <= parameterSlack)
            retained = new(target, domain.V.Max);
        else if (Math.Abs(previous - domain.V.Max) <= parameterSlack)
            retained = new(domain.V.Min, target);
        else
        {
            if (splineRound || seam is not { } held ||
                !TryPrepareRetainedCylinderRingTrim(body, original.Face, original.Use.Edge, held, rail, swapped, target, tolerance,
                    default, out var retainedRing))
                return false;
            edit = new(retainedRing.Face, new() { [retainedRing.Loop] = retainedRing.Trims }, retainedRing.Seam, retainedRing.ContinuedSeam);
            return true;
        }

        var trim = BrepPrimitives.RingIsoTrim(RingParameters(Along(start), target, swapped),
            RingParameters(Along(end), target, swapped), rail.Interval);
        if (splineRound)
        {
            var expected = surface.CreateIsoCurveAtV(target);
            if (Along(start) > Along(end))
                expected = expected.Reverse();
            expected = expected.Reparameterize(rail.Interval);
            if (rail.Curve is not BSplineCurve railSpline ||
                !expected.ToHomogeneousCurve().FitsDeviation(railSpline.ToHomogeneousCurve(), tolerance))
                return false;
        }
        var clip = new Bounds2d(domain.U, retained);
        var side = new RingSide(face, original.Use, seam);
        if (!TryContinueRingSide(body, side, original, rail, false, surface.Extract(clip), swapped, target, trim, tolerance, out var prepared))
            return !splineRound && seam is { } retainedSeam &&
                   TryTrimRetainedConicalRingSide(body, face, original, retainedSeam, rail, swapped, target, tolerance, out edit);
        var modeled = swapped ? clip.Transpose() : clip;
        if (splineRound && !SplineRingWallTrimsFit(prepared, modeled))
            return false;
        edit = prepared with { Face = new(face.NurbsForm, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute,
            modeled, face.SurfaceLabel) };
        return true;

        double Along(Point3d uv) => swapped ? uv.Y : uv.X;
        double Across(Point3d uv) => swapped ? uv.X : uv.Y;
    }

    private static bool PlanarRailFits(Brep body, BrepFaceId face, BrepEdgeId source, BrepEdge rail, AffineSurfaceChart chart,
        double tolerance)
    {
        if (rail.Curve is not BSplineCurve spline || !spline.TryReadOffsetCircle(tolerance, out var circle, out _) ||
            !HomogeneousBSplineCurve.MatchesConic(spline, circle.Frame, circle.Radius, circle.Radius))
            return false;
        var point = spline.Evaluate(rail.Interval.Evaluate(.37));
        if (body.ClassifyFaceUv(face, chart.ParametersOf(point), tolerance).Location != BrepFacePointLocation.Interior)
            return false;
        var center = new Bounds3d(circle.Center);
        foreach (var loopId in body.GetFace(face).Loops)
        {
            var loop = body.GetLoop(loopId);
            if (loop.Vertex is { } vertex && !ClearVertex(vertex))
                return false;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.SingularVertex is { } singular && !ClearVertex(singular))
                    return false;
                if (trim.Edge is not { } id || id == source)
                    continue;
                var edge = body.GetEdge(id);
                if (!CanBoundRingCurve(edge.Curve) || !Separated(BrepCurveGeometry.ToBoundedSpline(edge, tolerance), 0))
                    return false;
            }
        }
        return true;

        bool ClearVertex(BrepVertexId vertex) =>
            Math.Abs(body.GetVertex(vertex).Point.OffsetFrom(circle.Center).Length - circle.Radius) > tolerance;

        bool Separated(BSplineCurve curve, int depth)
        {
            // Positive rational weights contain the whole curve in its control hull.
            var bounds = new Bounds3d(curve.ControlPoints[0]);
            foreach (var control in curve.ControlPoints[1..])
                bounds = bounds.Include(control);
            if (bounds.MinimumDistanceTo(center) > circle.Radius + tolerance ||
                bounds.MaximumDistanceTo(center) < circle.Radius - tolerance)
                return true;
            var middle = double.Lerp(curve.DomainStart, curve.DomainEnd, .5);
            return depth < 16 && middle > curve.DomainStart && middle < curve.DomainEnd &&
                Separated(curve.Extract(new(curve.DomainStart, middle)), depth + 1) &&
                Separated(curve.Extract(new(middle, curve.DomainEnd)), depth + 1);
        }
    }
}
