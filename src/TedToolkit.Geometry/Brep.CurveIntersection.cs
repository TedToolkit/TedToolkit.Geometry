// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiIntersectCurveFace and SmApiIntersectCurveBrep, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A curve contact with the face that supplied its UV correspondence.</summary>
/// <typeparam name="T">A point or overlap contact.</typeparam>
/// <param name="Face">The face ID in the queried B-rep.</param>
/// <param name="Contact">The result on that face.</param>
public readonly record struct BrepFaceCurveContact<T>(BrepFaceId Face, T Contact);

/// <summary>A spatial contact and the per-face witnesses grouped at that contact.</summary>
/// <typeparam name="T">A point or overlap contact.</typeparam>
public sealed class BrepCurveContactGroup<T>
{
    private readonly BrepFaceCurveContact<T>[] _witnesses;

    internal BrepCurveContactGroup(List<BrepFaceCurveContact<T>> witnesses) => _witnesses = witnesses.ToArray();

    /// <summary>Gets the first contact in face order.</summary>
    public T Representative => _witnesses[0].Contact;

    /// <summary>Gets the face and parameter witnesses in face order.</summary>
    public ReadOnlySpan<BrepFaceCurveContact<T>> Witnesses => _witnesses;
}

/// <summary>The grouped spatial contacts and all contributing face witnesses.</summary>
public sealed class BrepCurveIntersectionResult
{
    private readonly BrepCurveContactGroup<CurveSurfacePointIntersection>[] _points;
    private readonly BrepCurveContactGroup<CurveSurfaceOverlap>[] _overlaps;

    internal BrepCurveIntersectionResult(BrepCurveContactGroup<CurveSurfacePointIntersection>[] points,
        BrepCurveContactGroup<CurveSurfaceOverlap>[] overlaps)
    {
        _points = points;
        _overlaps = overlaps;
    }

    /// <summary>Gets the point groups ordered by their representative curve parameters.</summary>
    public ReadOnlySpan<BrepCurveContactGroup<CurveSurfacePointIntersection>> Points => _points;

    /// <summary>Gets the overlap groups ordered by the start of their representative intervals.</summary>
    public ReadOnlySpan<BrepCurveContactGroup<CurveSurfaceOverlap>> Overlaps => _overlaps;
}

public sealed partial class Brep
{
    /// <summary>Intersects a curve with one trimmed face of this snapshot.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="curve">The spatial curve supported by <see cref="BSplineSurface.IntersectCurve"/>.</param>
    /// <param name="tolerance">The nonnegative finite model-space distance for curve and surface contact.</param>
    /// <param name="curveDomain">The closed range to search on the input curve, or its finite active range.</param>
    /// <param name="trimTolerance">The nonnegative finite model-space tolerance for treating a point as on a trim.</param>
    /// <returns>Isolated contacts on the face and overlap traces clipped to the face's UV loops.</returns>
    /// <remarks>Boundary contacts qualify. Each overlap is split at transitions across the outer loop or an inner loop.
    /// The resulting traces retain the input curve parameterization.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, curve range, or a tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve type or composed chart is unsupported.</exception>
    /// <exception cref="ArithmeticException">The intersection or trim representation exceeds the available precision.</exception>
    public CurveSurfaceIntersectionResult IntersectCurve(BrepFaceId face, ICurve3d curve, double tolerance = .001,
        ParameterInterval? curveDomain = null, double trimTolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if ((uint)face.Index >= _faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var range = BSplineSurface.ResolveIntersectionCurveDomain(curve, tolerance, curveDomain);
        ValidateTrimTolerance(trimTolerance);
        return IntersectFace(face, curve, tolerance, range, trimTolerance);
    }

    /// <summary>Intersects a curve with this B-rep's faces and groups coincident spatial contacts.</summary>
    /// <param name="curve">The spatial curve supported by <see cref="BSplineSurface.IntersectCurve"/>.</param>
    /// <param name="tolerance">The nonnegative finite distance for curve and surface contact and for grouping hits.</param>
    /// <param name="curveDomain">The closed range to search on the input curve, or its finite active range.</param>
    /// <param name="trimTolerance">The nonnegative finite model-space tolerance for treating a point as on a trim.</param>
    /// <returns>Spatial point and overlap groups with witnesses identifying each contributing face.</returns>
    /// <remarks>Two hits with the same position can have distinct curve parameters or UV coordinates.
    /// The group retains those witnesses. Overlap grouping checks the trace as well as its endpoints.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The curve range or a tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve type or composed chart is unsupported.</exception>
    /// <exception cref="ArithmeticException">The intersection or trim representation exceeds the available precision.</exception>
    public BrepCurveIntersectionResult IntersectCurve(ICurve3d curve, double tolerance = .001,
        ParameterInterval? curveDomain = null, double trimTolerance = 1e-5)
    {
        var range = BSplineSurface.ResolveIntersectionCurveDomain(curve, tolerance, curveDomain);
        ValidateTrimTolerance(trimTolerance);
        var points = new List<List<BrepFaceCurveContact<CurveSurfacePointIntersection>>>();
        var overlaps = new List<List<BrepFaceCurveContact<CurveSurfaceOverlap>>>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            var result = IntersectFace(face, curve, tolerance, range, trimTolerance);
            foreach (var point in result.Points)
            {
                var group = points.Find(group => group[0].Contact.CurvePoint.OffsetFrom(point.CurvePoint).Length <= tolerance);
                if (group is null)
                    points.Add([new(face, point)]);
                else
                    group.Add(new(face, point));
            }
            foreach (var overlap in result.Overlaps)
            {
                var group = overlaps.Find(group => SameTrace(group[0].Contact, overlap, tolerance));
                if (group is null)
                    overlaps.Add([new(face, overlap)]);
                else
                    group.Add(new(face, overlap));
            }
        }
        return new(points.OrderBy(group => group[0].Contact.CurveParameter)
                .Select(group => new BrepCurveContactGroup<CurveSurfacePointIntersection>(group)).ToArray(),
            overlaps.OrderBy(group => group[0].Contact.CurveParameters.Min)
                .Select(group => new BrepCurveContactGroup<CurveSurfaceOverlap>(group)).ToArray());
    }

    private CurveSurfaceIntersectionResult IntersectFace(BrepFaceId face, ICurve3d curve, double tolerance,
        ParameterInterval range, double trimTolerance)
    {
        var target = GetFace(face);
        var region = new FaceUvRegion(this, target);
        return IntersectFace(target.Surface, region, curve, tolerance, range, trimTolerance, region.Domain);
    }

    private static CurveSurfaceIntersectionResult IntersectFace(BSplineSurface surface, FaceUvRegion region,
        ICurve3d curve, double tolerance, ParameterInterval range, double trimTolerance, Bounds2d surfaceDomain)
    {
        return ClipFaceIntersections(surface.IntersectCurve(curve, tolerance, range, surfaceDomain), region, trimTolerance);
    }

    private static CurveSurfaceIntersectionResult ClipFaceIntersections(CurveSurfaceIntersectionResult supported,
        FaceUvRegion region, double trimTolerance)
    {
        var points = new List<CurveSurfacePointIntersection>();
        foreach (var hit in supported.Points)
            if (region.Contains(hit.SurfaceParameters, trimTolerance, hit.SurfacePoint))
                points.Add(hit);
        var overlaps = new List<CurveSurfaceOverlap>();
        foreach (var overlap in supported.Overlaps)
            region.Clip(overlap, points, overlaps);
        return new(points.OrderBy(hit => hit.CurveParameter).ToArray(), overlaps.OrderBy(hit => hit.CurveParameters.Min).ToArray());
    }

    private static bool SameTrace(CurveSurfaceOverlap first, CurveSurfaceOverlap second, double tolerance)
    {
        if (first.CurveParameters == second.CurveParameters && ReferenceEquals(first.SourceCurve, second.SourceCurve))
            return true;
        var a = At(first, 0);
        var b = At(first, 1);
        var c = At(second, 0);
        var d = At(second, 1);
        var forward = a.OffsetFrom(c).Length <= tolerance && b.OffsetFrom(d).Length <= tolerance;
        var reverse = a.OffsetFrom(d).Length <= tolerance && b.OffsetFrom(c).Length <= tolerance;
        if (!forward && !reverse)
            return false;

        if (first.SourceCurve is BSplineCurve spline && ReferenceEquals(first.SourceCurve, second.SourceCurve))
        {
            var firstRange = first.CurveParameters;
            var secondRange = second.CurveParameters;
            var common = spline.FindCoincidentSpans(spline, firstRange, secondRange, tolerance);
            return Covers(firstRange, common.Select(span => span.FirstParameters)) &&
                Covers(secondRange, common.Select(span => new ParameterInterval(span.SecondStartParameter, span.SecondEndParameter)));
        }

        for (var i = 1; i < 8; i++)
        {
            var fraction = i / 8d;
            var point = At(first, fraction);
            forward &= point.OffsetFrom(At(second, fraction)).Length <= tolerance;
            reverse &= point.OffsetFrom(At(second, 1 - fraction)).Length <= tolerance;
            if (!forward && !reverse)
                return false;
        }
        return true;

        static Point3d At(CurveSurfaceOverlap hit, double fraction) => hit.SourceCurve.Evaluate(
            hit.CurveParameters.Evaluate(fraction), fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);

        static bool Covers(ParameterInterval interval, IEnumerable<ParameterInterval> pieces)
        {
            var end = interval.Min;
            var resolution = 1e-12 * interval.Length;
            foreach (var piece in pieces.OrderBy(piece => piece.Min))
            {
                if (piece.Min > end + resolution)
                    return false;
                end = Math.Max(end, piece.Max);
                if (end >= interval.Max - resolution)
                    return true;
            }
            return false;
        }
    }

    private static void ValidateTrimTolerance(double trimTolerance)
    {
        if (!(trimTolerance >= 0 && double.IsFinite(trimTolerance)))
            throw new ArgumentOutOfRangeException(nameof(trimTolerance));
    }
}
