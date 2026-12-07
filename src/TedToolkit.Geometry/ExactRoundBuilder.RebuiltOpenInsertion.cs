// Follows SolidCore's original-face trimming and shared-edge insertion. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Trims and inserts a round made from rebuilt rails at an open edge of a planar solid.</summary>
    /// <param name="body">The source manifold solid with one planar boundary loop per face.</param>
    /// <param name="edge">The open edge with two incident support faces and one transverse cap at each end.</param>
    /// <param name="rails">The rebuilt rails. Their skin must reach both caps and each rail must lie on its corresponding support.</param>
    /// <param name="maximumDeviation">The positive finite model-space tolerance for the skin and the shared trims.</param>
    /// <param name="rounded">The new solid on success.</param>
    /// <param name="roundFace">The inserted face in the result.</param>
    /// <param name="cancellationToken">Cancels construction and trim classification.</param>
    /// <returns>True when the skin can be trimmed and inserted as one manifold face.</returns>
    /// <remarks>
    /// The end caps can have different inclinations. The operation finds each rail's contact with both caps,
    /// rebuilds the cap sections, and shares the spatial trim edges with the original faces. The input rail direction
    /// and support order can be reversed. The source solid and rebuilt rails are immutable.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The source or rails are null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryInsertRebuiltOpenRound(Brep body, BrepEdgeId edge, RebuiltRoundRails rails, double maximumDeviation,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(rails);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        cancellationToken.ThrowIfCancellationRequested();

        rounded = null;
        roundFace = default;
        var source = body.GetEdge(edge);
        var tolerance = Math.Min(maximumDeviation, body.Tolerance / 2);
        if (!(tolerance > 0) || source.StartVertex is not { } start || source.EndVertex is not { } end || start == end)
            return false;

        try
        {
            if (!TryReadTaperFaces(body, tolerance, out var faces))
                return false;
            var neighbors = faces.Where(face => face.Uses.Any(use => use.Edge == edge)).ToArray();
            if (neighbors.Length != 2)
                return false;
            var first = neighbors[0];
            var second = neighbors[1];
            var origin = body.GetVertex(start).Point;
            var last = body.GetVertex(end).Point;
            if (!last.OffsetFrom(origin).TryNormalizeDirection(out var axis) ||
                !TryReadPlanarRoundCap(body, faces, first, second, edge, start, out var capStart) ||
                !TryReadPlanarRoundCap(body, faces, first, second, edge, end, out var capEnd) || capStart.Face.Id == capEnd.Face.Id ||
                axis.Dot(capStart.Face.Inward) <= AngularRoundoff || axis.Dot(capEnd.Face.Inward) >= -AngularRoundoff)
                return false;

            var side = ReadOpenRoundSide(first, second, capStart.FirstEnd, capStart.SecondEnd, origin);
            if (side == 0 || ReadOpenRoundSide(first, second, capEnd.FirstEnd, capEnd.SecondEnd, last) != side ||
                !TryCreateRebuiltRoundSheet(rails, tolerance, out var sheet, cancellationToken: cancellationToken) || sheet.Edges.Length != 4)
                return false;
            var surface = sheet.GetFace(new(0)).NurbsForm;
            var domain = surface.ActiveSurfaceBounds;
            var v = domain.V;
            if (surface.Evaluate(domain.U.Max, v.Min).OffsetFrom(surface.Evaluate(domain.U.Min, v.Min)).Dot(axis) < 0)
                surface = surface.ReverseU();
            if (!OnRebuiltSupport(surface.Evaluate(domain.U.Midpoint, v.Min), first, tolerance) ||
                !OnRebuiltSupport(surface.Evaluate(domain.U.Midpoint, v.Max), second, tolerance))
                surface = surface.ReverseV();

            var a = surface.CreateIsoCurveAtV(v.Min);
            var b = surface.CreateIsoCurveAtV(v.Max);
            var corner = side > 0 ? BrepFacePointLocation.Interior : BrepFacePointLocation.Outside;
            if (!TryCutRebuiltRoundEnd(body, surface, a, b, capStart, start, true, corner, tolerance, cancellationToken, out var startCut) ||
                !TryCutRebuiltRoundEnd(body, surface, a, b, capEnd, end, false, corner, tolerance, cancellationToken, out var endCut))
                return false;

            var cutA = (BSplineCurve)startCut.RoundTrim;
            var cutB = (BSplineCurve)endCut.RoundTrim;
            var startRange = RebuiltTrimURange(cutA);
            var endRange = RebuiltTrimURange(cutB);
            if (!(startRange.Max < endRange.Min))
                return false;
            var firstRange = new ParameterInterval(cutA.ControlPoints[0].X, cutB.ControlPoints[0].X);
            var secondRange = new ParameterInterval(cutA.ControlPoints[^1].X, cutB.ControlPoints[^1].X);
            if (!FitsRebuiltOpenRail(body, first, a, firstRange, tolerance, cancellationToken) ||
                !FitsRebuiltOpenRail(body, second, b, secondRange, tolerance, cancellationToken))
                return false;

            var retained = new Bounds2d(new(startRange.Min, endRange.Max), v);
            if (!ClearsPlanarFaces(faces, first, second, capStart, capEnd, surface.Extract(retained), tolerance) ||
                !TryAssembleOpenRound(body, edge, start, end, first, second, startCut, endCut, surface, null, out rounded))
                return false;

            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryCutRebuiltRoundEnd(Brep body, BSplineSurface surface, BSplineCurve first, BSplineCurve second,
        PlanarTaperCap cap, BrepVertexId vertex, bool atStart, BrepFacePointLocation corner, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out OpenRoundEnd? result)
    {
        result = null;
        var origin = body.GetVertex(vertex).Point;
        var plane = new Plane3d(origin, cap.Face.Inward);
        if (!TryDropRebuiltRailOnCap(first, plane, atStart, tolerance, out var a) ||
            !TryDropRebuiltRailOnCap(second, plane, atStart, tolerance, out var b))
            return false;

        var domain = surface.ActiveSurfaceBounds;
        var start = new Point3d(a.Parameter, domain.V.Min, 0);
        var end = new Point3d(b.Parameter, domain.V.Max, 0);
        BSplineCurve curve;
        BSplineCurve trim;
        var firstSection = surface.CreateIsoCurveAtU(a.Parameter);
        if (a.Parameter == b.Parameter && firstSection.ControlPoints.ToArray().All(p =>
                Math.Abs(p.OffsetFrom(origin).Dot(cap.Face.Inward)) <= tolerance / 8))
        {
            curve = firstSection;
            trim = new LineSegment3d(start, end).ToBSplineCurve(new(curve.DomainStart, curve.DomainEnd));
        }
        else
        {
            var planeSupport = OpenBlendPlane(cap.Face.Chart);
            if (!SurfaceIntersections.TryTraceSurfacePlaneSection(surface, domain, planeSupport, a.Point, b.Point, out var section,
                    tolerance: tolerance / 32, cancellationToken: cancellationToken))
                return false;
            curve = WithOpenTrimEnds(section.Curve, a.Point, b.Point);
            trim = WithOpenTrimEnds(section.SurfaceParameters, start, end);
            var controls = trim.ControlPoints.ToArray();
            var uSlack = OpenChartRoundoff(domain.U);
            var vSlack = OpenChartRoundoff(domain.V);
            var previous = domain.V.Min;
            for (var i = 0; i < controls.Length; i++)
            {
                var point = controls[i];
                if (point.Y < previous - vSlack || !domain.U.Contains(point.X, uSlack) || !domain.V.Contains(point.Y, vSlack))
                    return false;
                previous = Math.Max(previous, domain.V.Clamp(point.Y));
                controls[i] = new(domain.U.Clamp(point.X), previous, 0);
            }
            trim = new(trim.Degree, controls, trim.Knots, trim.Weights);
            if (!CheckCylindricalEndLift(surface, trim, curve, tolerance))
                return false;
        }

        if (!FitsOpenRoundEnd(body, cap, origin, curve, corner, tolerance))
            return false;
        result = MakePlanarOpenRoundEnd(body, cap, vertex, curve, trim);
        return true;
    }

    private static bool TryDropRebuiltRailOnCap(BSplineCurve rail, Plane3d plane, bool atStart, double tolerance,
        out (double Parameter, Point3d Point) contact)
    {
        contact = default;
        var intersections = rail.IntersectPlane(plane, coplanarTolerance: tolerance / 16);
        if (intersections is [{ IsRange: false } hit])
        {
            contact = (hit.Parameters.Min, hit.Point);
            return true;
        }
        if (intersections.Length != 0)
            return false;
        var parameter = atStart ? rail.DomainStart : rail.DomainEnd;
        var point = rail.Evaluate(parameter);
        if (Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal)) > tolerance / 8)
            return false;
        contact = (parameter, point);
        return true;
    }

    private static bool OnRebuiltSupport(Point3d point, PlanarTaperFace face, double tolerance) =>
        Math.Abs(point.OffsetFrom(face.Chart.Frame.Origin).Dot(face.Inward)) <= tolerance;

    private static ParameterInterval RebuiltTrimURange(BSplineCurve trim)
    {
        var range = ParameterInterval.Empty;
        foreach (var control in trim.ControlPoints)
            range = range.Include(control.X);
        return range;
    }

    private static bool FitsRebuiltOpenRail(Brep body, PlanarTaperFace face, BSplineCurve rail, ParameterInterval interval,
        double tolerance, CancellationToken cancellationToken)
    {
        if (!body.TryClassifyFaceCurve(face.Id, rail, interval, out var classification, tolerance, cancellationToken) ||
            classification.Intervals.IsEmpty)
            return false;
        foreach (var part in classification.Intervals)
            if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior)
                return false;
        var slack = OpenChartRoundoff(interval);
        foreach (var point in classification.IsolatedContacts)
            if (point.Parameter > interval.Min + slack && point.Parameter < interval.Max - slack)
                return false;
        return true;
    }
}
