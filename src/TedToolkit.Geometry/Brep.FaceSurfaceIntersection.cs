// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts query/face_surface.rs::face_surface_intersect and the paired trim processing of topology/face/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>A spatial section and two UV traces sharing the same curve parameter interval.</summary>
/// <param name="Curve">The bounded model-space section.</param>
/// <param name="FaceParameters">The UV trace in the face's modeled chart, stored in XY.</param>
/// <param name="ToolParameters">The UV trace in the tool surface's input chart, stored in XY.</param>
/// <param name="Kind">Whether the supports cross, are tangent, or bound a coincident portion along this section.</param>
public sealed record BrepFaceSurfaceSection(ICurve3d Curve, BSplineCurve FaceParameters, BSplineCurve ToolParameters,
    SplineSectionKind Kind);

/// <summary>A trimmed face's sections and point contacts with an independent bounded surface.</summary>
public sealed class BrepFaceSurfaceIntersection
{
    private readonly BrepFaceSurfaceSection[] _sections;
    private readonly SurfaceIntersectionSample[] _points;
    private readonly SurfaceIntersectionSample[] _junctions;

    internal BrepFaceSurfaceIntersection(BrepFaceSurfaceSection[] sections, SurfaceIntersectionSample[] points,
        SurfaceIntersectionSample[] junctions)
    {
        _sections = sections;
        _points = points;
        _junctions = junctions;
    }

    /// <summary>Gets the retained curves, including boundaries of coincident portions.</summary>
    public ReadOnlySpan<BrepFaceSurfaceSection> Sections => _sections;

    /// <summary>Gets isolated contacts, with the face UV first and the tool UV second.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;

    /// <summary>Gets the tangent junctions between retained crossing branches.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Junctions => _junctions;
}

public sealed partial class Brep
{
    /// <summary>Intersects a trimmed face with a bounded affine plane in the caller's coordinates.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="tool">The independent affine plane, with its original scale and axes.</param>
    /// <param name="toolDomain">The finite positive-area tool rectangle.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the support solve.</param>
    /// <param name="cancellationToken">Cancels trim recovery and section processing.</param>
    /// <returns>The sections and contacts within the face's trims and the tool rectangle.</returns>
    /// <remarks>Missing spline trims can be recovered for this query. Isolated contacts have UV witnesses on both supports.</remarks>
    /// <exception cref="ArgumentNullException">The tool is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, domain, or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The face's procedural support or coincident chart cannot be intersected.</exception>
    /// <exception cref="ArithmeticException">A section, trim, or parameter witness cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepFaceSurfaceIntersection IntersectFaceSurface(BrepFaceId face, PlanarSurface3d tool, Bounds2d toolDomain,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(tool);
        cancellationToken.ThrowIfCancellationRequested();
        return IntersectFaceSurface(face, tool.CreatePatch(toolDomain), toolDomain, tool, tolerance, cancellationToken);
    }

    /// <summary>Intersects a trimmed face with a bounded tensor-product spline in its input chart.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="tool">The independent spline surface, for example a rational form of an analytic tool.</param>
    /// <param name="toolDomain">The finite positive-area rectangle inside the tool's active chart.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the support solve.</param>
    /// <param name="cancellationToken">Cancels trim recovery and section processing.</param>
    /// <returns>The sections and contacts within the face's trims and the tool rectangle.</returns>
    /// <inheritdoc cref="IntersectFaceSurface(BrepFaceId, PlanarSurface3d, Bounds2d, double, CancellationToken)" path="/exception"/>
    public BrepFaceSurfaceIntersection IntersectFaceSurface(BrepFaceId face, BSplineSurface tool, Bounds2d toolDomain,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(tool);
        return IntersectFaceSurface(face, tool, toolDomain, SurfaceParameterCurves.TryReadAffinePatch(tool, relativeTolerance: 0),
            tolerance, cancellationToken);
    }

    private BrepFaceSurfaceIntersection IntersectFaceSurface(BrepFaceId faceId, BSplineSurface tool, Bounds2d toolDomain,
        PlanarSurface3d? toolPlane, double tolerance, CancellationToken cancellationToken)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        tool.ValidateActiveDomain(toolDomain, nameof(toolDomain));
        if (!(double.IsFinite(toolDomain.Width) && toolDomain.Width > 0 && double.IsFinite(toolDomain.Height) && toolDomain.Height > 0))
            throw new ArgumentOutOfRangeException(nameof(toolDomain));
        var face = RequireFaceForQuery(faceId);
        if (face.ProceduralBlend is not null)
            throw new NotSupportedException("Procedural intersections require the exact blend definition.");
        var surface = face.Surface;
        var faceRegion = new FaceUvRegion(this, face, trimRecoveryTolerance: tolerance, cancellationToken: cancellationToken);
        var toolRegion = new FaceUvRegion(tool);
        var facePlane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(surface, relativeTolerance: 0);
        var sections = new List<BrepFaceSurfaceSection>();
        var points = new List<SurfaceIntersectionSample>();
        var junctions = new List<SurfaceIntersectionSample>();
        if (facePlane is not null && toolPlane is not null)
        {
            var hit = SurfaceIntersections.IntersectPlanes(facePlane, faceRegion.Domain, toolPlane, toolDomain, tolerance);
            if (hit.Kind == PlanePlaneIntersectionKind.Region)
                AddCoincident(CoincidentSplineTrimCharts.ForWholeCurves(
                    uv => MapPlane(uv, facePlane, toolPlane), uv => MapPlane(uv, toolPlane, facePlane)));
            else if (hit.Segment is { } segment)
            {
                var start = hit.Vertices[0];
                var end = hit.Vertices[1];
                AddSection(segment.ToBSplineCurve(), UvLine(start.FirstParameters, end.FirstParameters),
                    UvLine(start.SecondParameters, end.SecondParameters), hit.SupportingPlanesCoincident
                        ? SplineSectionKind.CoincidentBoundary : SplineSectionKind.Crossing);
            }
            else if (hit.Kind == PlanePlaneIntersectionKind.Point)
                AddPoint(points, hit.Vertices[0]);
        }
        else
        {
            var hit = (toolPlane is not null
                ? SurfaceIntersections.IntersectLabeledSpherePlane(face, toolPlane, toolDomain, tolerance, sphereFirst: true) : null)
                ?? SurfaceIntersections.IntersectSplineSupports(surface, faceRegion.Domain, tool, toolDomain,
                    tolerance, useTrimBoundaries: true, cancellationToken: cancellationToken);
            cancellationToken.ThrowIfCancellationRequested();
            if (hit.TrimCharts is { } charts)
                AddCoincident(charts);
            else if (!hit.Overlaps.IsEmpty)
                throw new NotSupportedException("The coincident portion has no supported trim correspondence.");
            foreach (var curve in hit.Curves)
                AddSection(curve.Curve, curve.FirstParameters, curve.SecondParameters, curve.Kind);
            foreach (var point in hit.Points)
                AddPoint(points, point);
            foreach (var junction in hit.Junctions)
                AddPoint(junctions, junction);
        }
        cancellationToken.ThrowIfCancellationRequested();
        points.RemoveAll(point => sections.Any(section => IsEndAt(section, point)));
        junctions.RemoveAll(point => sections.Count(section => IsEndAt(section, point)) < 2);
        return new(sections.ToArray(), points.ToArray(), junctions.ToArray());

        void AddCoincident(CoincidentSplineTrimCharts charts)
        {
            var trims = faceRegion.ReadTrimCurves().ToArray();
            var implicitBoundary = trims.Length == 0;
            foreach (var firstUv in implicitBoundary ? RectangleSides(faceRegion.Domain) : trims)
                foreach (var (own, mapped) in charts.FirstToSecond(firstUv, cancellationToken))
                    AddSection(null, own, mapped, SplineSectionKind.CoincidentBoundary);
            foreach (var secondUv in RectangleSides(toolDomain))
                foreach (var (own, mapped) in charts.SecondToFirst(secondUv, cancellationToken))
                    AddSection(null, mapped, own, SplineSectionKind.CoincidentBoundary,
                        excludeFaceBoundary: true, implicitBoundary: implicitBoundary);
        }

        void AddSection(BSplineCurve? curve, BSplineCurve firstUv, BSplineCurve secondUv, SplineSectionKind kind,
            bool excludeFaceBoundary = false, bool implicitBoundary = false)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var range = new ParameterInterval(firstUv.DomainStart, firstUv.DomainEnd);
            if (!(range.Length > 0 && range.Min == secondUv.DomainStart && range.Max == secondUv.DomainEnd))
                throw new ArithmeticException("The section parameter curves do not share one interval.");
            var a = faceRegion.FindCurveCuts(firstUv, out var resolution, cancellationToken, faceRegion.Domain);
            var b = toolRegion.FindCurveCuts(secondUv, out _, cancellationToken, toolDomain);
            var cuts = new List<double> { range.Min };
            foreach (var cut in a.Concat(b).Order())
                if (cut - cuts[^1] > resolution && range.Max - cut > resolution)
                    cuts.Add(cut);
            cuts.Add(range.Max);
            var accepted = new List<ParameterInterval>();
            for (var i = 1; i < cuts.Count; i++)
            {
                var from = cuts[i - 1];
                var to = cuts[i];
                var middle = double.Lerp(from, to, .5);
                var uv = ReadUv(firstUv, middle);
                var location = ReadLocation(uv);
                if (location == FaceUvRegion.UvLocation.Outside ||
                    !toolDomain.Contains(ReadUv(secondUv, middle), toolRegion.Resolution) ||
                    excludeFaceBoundary && (location == FaceUvRegion.UvLocation.Boundary ||
                        implicitBoundary && OnRectangle(faceRegion.Domain, uv, faceRegion.Resolution)))
                    continue;
                if (accepted.Count != 0 && accepted[^1].Max == from &&
                    !firstUv.HasPointQueryBreak(from) && !secondUv.HasPointQueryBreak(from))
                    accepted[^1] = new(accepted[^1].Min, to);
                else
                    accepted.Add(new(from, to));
            }
            foreach (var interval in accepted)
            {
                var first = interval == range ? firstUv : firstUv.Extract(interval);
                var second = interval == range ? secondUv : secondUv.Extract(interval);
                ICurve3d spatial = curve is null ? new CurveOnSurface(surface, first) :
                    (interval == range ? curve : curve.Extract(interval));
                sections.Add(new(spatial, first, second, kind));
            }
            if (excludeFaceBoundary)
                return;
            foreach (var cut in cuts)
            {
                if (accepted.Any(interval => interval.Contains(cut)))
                    continue;
                AddCut(cut, cut == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (range.Min < cut && cut < range.Max &&
                    (firstUv.HasPointQueryBreak(cut) || secondUv.HasPointQueryBreak(cut)))
                    AddCut(cut, SplineKnotSide.Left);
            }

            void AddCut(double parameter, SplineKnotSide side)
            {
                var first = ReadUv(firstUv, parameter, side);
                var second = ReadUv(secondUv, parameter, side);
                if (ReadLocation(first) == FaceUvRegion.UvLocation.Outside || !toolDomain.Contains(second, toolRegion.Resolution))
                    return;
                var uv = surface.ActiveSurfaceBounds.Clamp(first);
                var point = curve?.Evaluate(parameter, side) ?? surface.Evaluate(uv.X, uv.Y);
                AddPoint(points, new(point, first, second));
            }
        }

        FaceUvRegion.UvLocation ReadLocation(Point2d uv) => faceRegion.Domain.Contains(uv, faceRegion.Resolution)
            ? faceRegion.Classify(uv, out _) : FaceUvRegion.UvLocation.Outside;

        void AddPoint(List<SurfaceIntersectionSample> target, SurfaceIntersectionSample sample)
        {
            if (ReadLocation(sample.FirstParameters) != FaceUvRegion.UvLocation.Outside &&
                toolDomain.Contains(sample.SecondParameters, toolRegion.Resolution) && !target.Any(old => SameContact(old, sample)))
                target.Add(sample);
        }

        bool IsEndAt(BrepFaceSurfaceSection section, SurfaceIntersectionSample sample)
        {
            return MatchesEnd(section.Curve.DomainStart, SplineKnotSide.Right) || MatchesEnd(section.Curve.DomainEnd, SplineKnotSide.Left);

            bool MatchesEnd(double parameter, SplineKnotSide side) => SameContact(
                new(section.Curve.Evaluate(parameter, side), ReadUv(section.FaceParameters, parameter, side),
                    ReadUv(section.ToolParameters, parameter, side)), sample);
        }

        bool SameContact(SurfaceIntersectionSample a, SurfaceIntersectionSample b) =>
            a.Point.OffsetFrom(b.Point).Length <= tolerance &&
            a.FirstParameters.OffsetFrom(b.FirstParameters).Length <= faceRegion.Resolution &&
            a.SecondParameters.OffsetFrom(b.SecondParameters).Length <= toolRegion.Resolution;
    }

    private static bool OnRectangle(Bounds2d box, Point2d point, double tolerance) =>
        Math.Abs(point.X - box.Min.X) <= tolerance || Math.Abs(point.X - box.Max.X) <= tolerance ||
        Math.Abs(point.Y - box.Min.Y) <= tolerance || Math.Abs(point.Y - box.Max.Y) <= tolerance;

    private static Point2d ReadUv(BSplineCurve curve, double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = curve.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    private static BSplineCurve MapPlane(BSplineCurve curve, PlanarSurface3d from, PlanarSurface3d to)
    {
        var controls = new Point3d[curve.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var point = curve.ControlPoints[i];
            var uv = to.GetParameters(from.Evaluate(point.X, point.Y));
            controls[i] = new(uv.X, uv.Y, 0);
        }
        return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
    }

    private static BSplineCurve[] RectangleSides(Bounds2d box)
    {
        Point2d bottomRight = new(box.Max.X, box.Min.Y);
        Point2d topLeft = new(box.Min.X, box.Max.Y);
        return [UvLine(box.Min, bottomRight), UvLine(bottomRight, box.Max), UvLine(box.Max, topLeft), UvLine(topLeft, box.Min)];
    }

    private static BSplineCurve UvLine(Point2d from, Point2d to) => new(1, [new(from.X, from.Y, 0), new(to.X, to.Y, 0)], [0, 0, 1, 1]);
}
