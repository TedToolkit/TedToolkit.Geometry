// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the side traces of CalcEndCapEdges in solidcore/src/blend/blend_corner/end.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record CylinderRetrySupportCut(BrepFaceId Owner, BrepEdgeId HeldSide, BrepVertexId Corner,
        double RailParameter, BSplineCurve Curve, BSplineCurve OwnerParameters, BSplineCurve CapParameters,
        double OwnerLiftGap, double CapLiftGap);

    internal sealed record CylinderRetryEndCuts(PlanarSurface3d Plane, Bounds2d Domain,
        CylinderRetrySupportCut Wall, CylinderRetrySupportCut Pocket);

    internal sealed record CylinderRetrySupportCuts(CylinderRetryEndCuts Near, CylinderRetryEndCuts Far);

    internal static CylinderRetrySupportCuts? TryPrepareCylinderRetryEndCuts(Brep body, PreparedCylinderRetry retry,
        double tolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return null;
        try
        {
            var near = Prepare(retry.Near, retry.Rails.Curved, retry.CylinderFace, retry.Near.TangentRuling);
            var far = Prepare(retry.Far, retry.Rails.Flat, retry.Far.PlaneFace, retry.Far.PocketContinuation);
            return near is not null && far is not null ? new(near, far) : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        CylinderRetryEndCuts? Prepare(CylinderRetryHeldEnd end, CylinderRetryBranch branch, BrepFaceId wall, BrepEdgeId wallSide)
        {
            var corner = body.GetVertex(end.Vertex).Point;
            var wallEnd = branch.Wall.End.Point;
            var pocketEnd = branch.Pocket.End.Point;
            var span = Math.Max(wallEnd.OffsetFrom(corner).Length, pocketEnd.OffsetFrom(corner).Length);
            var across = wallEnd.OffsetFrom(corner);
            if (!(end.EndPlane.IsValid && span > tolerance && double.IsFinite(2 * span)) ||
                !Frame3d.TryCreateFromStep(end.EndPlane.Origin, end.EndPlane.Normal, across, out var frame))
                return null;
            var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
            var window = new Bounds2d(-2 * span, -2 * span, 2 * span, 2 * span);
            var wallCut = TryReadRetryEndSupportCut(body, wall, wallSide, end.Vertex, branch.Wall, plane, window,
                tolerance, cancellationToken);
            var pocketCut = TryReadRetryEndSupportCut(body, retry.PocketFace, end.PocketContinuation, end.Vertex,
                branch.Pocket, plane, window, tolerance, cancellationToken);
            return wallCut is not null && pocketCut is not null ? new(plane, window, wallCut, pocketCut) : null;
        }
    }

    private sealed record RetryEndSection(BSplineCurve Curve, BSplineCurve? OwnerParameters);

    private static CylinderRetrySupportCut? TryReadRetryEndSupportCut(Brep body, BrepFaceId owner, BrepEdgeId heldSide,
        BrepVertexId cornerId, CylinderRetryContactRail rail, PlanarSurface3d plane, Bounds2d planeDomain,
        double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var corner = body.GetVertex(cornerId).Point;
        var contact = rail.End.Point;
        var clock = rail.End.Parameters.Min;
        var face = body.GetFace(owner);
        if (face.Tolerance > 0)
            tolerance = Math.Min(tolerance, face.Tolerance);
        if (body.Tolerance > 0)
            tolerance = Math.Min(tolerance, body.Tolerance);
        var support = face.Surface;
        var domain = support.ActiveSurfaceBounds;
        var cap = plane.CreatePatch(planeDomain);
        var fit = tolerance / 8;
        if (!(fit > 0 && clock >= rail.Curve.DomainStart && clock <= rail.Curve.DomainEnd) ||
            !Close(rail.Curve.Evaluate(clock, rail.End.Side), contact, fit) ||
            !ReadHeldRetryEndUv(body, owner, heldSide, cornerId, out var heldUv))
            return null;

        RetryEndSection? section = face.SurfaceLabel switch
        {
            CylinderFaceLabel => ReadCylinder(),
            SphereFaceLabel sphere => ReadSphere(sphere),
            _ when face.Plane is { } stockPlane => ReadPlane(stockPlane),
            _ => null
        };
        if (section is null || !Close(section.Curve.Evaluate(section.Curve.DomainStart), corner, fit) ||
            !Close(section.Curve.Evaluate(section.Curve.DomainEnd, SplineKnotSide.Left), contact, fit))
            return null;

        // Keep the topological corner and the independently solved rail point exactly. Any change
        // to the end controls is charged to both complete paired lifts below.
        var curve = ReplaceRetryCutEnds(section.Curve, corner, contact);
        if (!HasMonotoneRetryCutControls(curve, corner, contact))
            return null;
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var ownerUv = section.OwnerParameters;
        if (ownerUv is null)
        {
            if (support.DropCurve(curve, SurfaceCurveDropBranchSelection.Closest, fit, range, domain,
                    keepDistant: false, cancellationToken: cancellationToken) is not [var drop])
                return null;
            ownerUv = drop.Trace.ParameterCurve;
        }
        if (ownerUv.DomainStart != range.Min || ownerUv.DomainEnd != range.Max)
            return null;
        ownerUv = ReplaceRetryCutEnds(ownerUv, heldUv, ownerUv.ControlPoints[^1]);
        var capUv = ProjectRetryCut(curve, plane);

        var trace = new CurveOnSurface(support, ownerUv);
        var location = body.ClassifyFaceCurve(owner, trace, tolerance, cancellationToken);
        if (location.Intervals is not [var interior] || interior.Parameters != range ||
            interior.Start.Classification.Vertex != cornerId ||
            interior.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
            interior.End.Classification.Location != BrepFacePointLocation.Interior ||
            !CurveGapQueries.TryBoundLiftGapInDomain(curve, ownerUv, support, domain, range, tolerance,
                cancellationToken, out var ownerGap, allowPolynomialTaylor: true) ||
            !CurveGapQueries.TryBoundLiftGapInDomain(curve, capUv, cap, planeDomain, range, tolerance,
                cancellationToken, out var capGap, allowPolynomialTaylor: true))
            return null;
        return new(owner, heldSide, cornerId, clock, curve, ownerUv, capUv, ownerGap, capGap);

        RetryEndSection? ReadCylinder()
        {
            var section = SurfaceIntersections.IntersectLabeledCylinderPlane(face, domain, plane, planeDomain,
                tolerance, cylinderFirst: true, cancellationToken);
            RetryEndSection? selected = null;
            if (section is null)
                return null;
            foreach (var part in section.Curves)
            {
                if (part.Kind != SplineSectionKind.Crossing ||
                    !TryReadRetrySectionClock(part.Curve, corner, fit, out var first) ||
                    !TryReadRetrySectionClock(part.Curve, contact, fit, out var last) || first == last)
                    continue;
                if (selected is not null)
                    return null;
                var span = new ParameterInterval(Math.Min(first, last), Math.Max(first, last));
                var spatial = part.Curve.Extract(span);
                var trim = part.FirstParameters.Extract(span);
                selected = first < last ? new(spatial, trim) : new(spatial.Reverse(), trim.Reverse());
            }
            return selected;
        }

        RetryEndSection? ReadSphere(SphereFaceLabel label)
        {
            // The held partial sphere need not have the canonical full-longitude knot layout.
            // Use the analytic section circle, then prove its lift in the actual stock chart.
            var from = corner.OffsetFrom(label.Frame.Origin).Dot(label.Frame.ZAxis);
            var to = contact.OffsetFrom(label.Frame.Origin).Dot(label.Frame.ZAxis);
            if (!(from > tolerance && to > tolerance))
                return null;
            var section = SurfaceIntersections.IntersectSpherePlane(new(label.Frame, label.Radius),
                new(0, 0, Math.Tau, Math.PI / 2), plane, planeDomain, tolerance);
            if (section.CircleSupport is not { } circle ||
                !corner.OffsetFrom(circle.Center).TryNormalizeDirection(out var begin) ||
                !contact.OffsetFrom(circle.Center).TryNormalizeDirection(out var finish) ||
                !(begin.Dot(finish) > 0) ||
                !begin.Cross(finish).TryNormalizeDirection(out var normal) ||
                !Frame3d.TryCreateFromStep(circle.Center, normal, begin, out var frame))
                return null;
            var smallArc = new CircularArc3d(new Circle3d(frame, circle.Radius), 0, begin.AngleTo(finish));
            return new(smallArc.ToBSplineCurve(), null);
        }

        RetryEndSection? ReadPlane(PlanarSurface3d stockPlane)
        {
            var hit = SurfaceIntersections.IntersectPlanes(stockPlane, domain, plane, planeDomain, tolerance);
            if (hit.Segment is not { } segment || hit.SupportingPlanesCoincident ||
                !TryReadRetrySectionClock(segment, corner, fit, out _) ||
                !TryReadRetrySectionClock(segment, contact, fit, out _))
                return null;
            var line = new LineSegment3d(corner, contact).ToBSplineCurve();
            return new(line, ProjectRetryCut(line, stockPlane));
        }

        static bool Close(Point3d first, Point3d second, double within)
        {
            var distance = CertifiedGeometry.Distance(first, second);
            return distance.AtMost(within) == ToleranceVerdict.Yes;
        }
    }

    private static bool ReadHeldRetryEndUv(Brep body, BrepFaceId face, BrepEdgeId side, BrepVertexId corner,
        out Point3d uv)
    {
        uv = default;
        var edge = body.GetEdge(side);
        var starts = edge.StartVertex == corner;
        if (starts == (edge.EndVertex == corner) || body.GetRadialEdgeUses(side) is not [var a, var b] ||
            (a.Face == face) == (b.Face == face))
            return false;
        var use = a.Face == face ? a : b;
        var loop = body.GetLoop(body.GetFace(face).Loops[use.LoopIndex]);
        if (loop.GetTrim(use.TrimIndex).ParameterCurve is not { } trim ||
            trim.DomainStart != edge.Interval.Min || trim.DomainEnd != edge.Interval.Max)
            return false;
        uv = trim.Evaluate(starts ? edge.Interval.Min : edge.Interval.Max,
            starts ? SplineKnotSide.Right : SplineKnotSide.Left);
        return uv.IsFinite && uv.Z == 0;
    }

    private static bool TryReadRetrySectionClock(ICurve3d curve, Point3d point, double tolerance, out double clock)
    {
        clock = default;
        var hits = curve.SolvePoint(point, new(CurvePointQuery.Intersect, tolerance));
        if (hits is not [var hit] || hit.IsRange || !(hit.Distance <= tolerance))
            return false;
        clock = hit.Parameters.Min;
        return true;
    }

    private static bool HasMonotoneRetryCutControls(BSplineCurve curve, Point3d first, Point3d last)
    {
        if (!curve.IsClamped || curve.Degree is not (1 or 2) || curve.ControlPoints.Length != curve.Degree + 1)
            return false;
        var chord = new RoundedVector3d(last) - new RoundedVector3d(first);
        var points = curve.ControlPoints;
        for (var i = 1; i < points.Length; i++)
        {
            var step = new RoundedVector3d(points[i]) - new RoundedVector3d(points[i - 1]);
            if (!(step.Dot(chord).Low > 0))
                return false;
        }

        // Ordered controls and positive weights give a strictly increasing chord projection
        // for these linear and quadratic Bezier sections even after endpoint reconciliation.
        return true;
    }

    private static BSplineCurve ReplaceRetryCutEnds(BSplineCurve curve, Point3d first, Point3d last)
    {
        var points = curve.ControlPoints.ToArray();
        points[0] = first;
        points[^1] = last;
        return BSplineCurve.FromControlNet(curve.Degree, points, curve.Knots, curve.Weights);
    }

    private static BSplineCurve ProjectRetryCut(BSplineCurve curve, PlanarSurface3d plane)
    {
        var points = Array.ConvertAll(curve.ControlPoints.ToArray(), point => SurfaceIntersections.ProjectToPlane(plane, point));
        return BSplineCurve.FromControlNet(curve.Degree,
            Array.ConvertAll(points, uv => new Point3d(uv.X, uv.Y, 0)), curve.Knots, curve.Weights);
    }
}
