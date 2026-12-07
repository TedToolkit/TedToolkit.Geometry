// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_surface_replace.rs and the corresponding support checks in solidcore-ops.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Exact support and trim information for a single face in a replacement check.</summary>
/// <param name="Surface">The planar, spline, or placed revolution support.</param>
/// <param name="Boundary">The complete homogeneous trim hull, when available.</param>
/// <param name="HasLinearLoop">Whether the boundary is one loop of straight edges.</param>
/// <param name="EdgeCount">The number of edge uses across all trim loops.</param>
/// <param name="Closed">Whether the support was already identified as closed in either parameter direction.</param>
public readonly record struct FaceReplacementSupport3d(ISurface3d Surface,
    ReadOnlyMemory<HomogeneousPoint3d> Boundary, bool HasLinearLoop, int EdgeCount, bool Closed = false);

/// <summary>Qualifies a matched skin for planar-face replacement by conservative support hulls.</summary>
public static class FormSurfaceReplacement3d
{
    private const int MaximumControls = 262_144;
    private const int MaximumWallControls = 8192;
    private const int MaximumSkinEdges = 16_384;
    private const int MaximumSpanChecks = 5_000_000;
    private const double MinimumWeight = 1e-12;

    /// <summary>Bounds the face's signed height above an oriented plane using its complete support.</summary>
    /// <param name="face">The exact face support and, for a plane, its finite trim hull.</param>
    /// <param name="plane">The plane whose unit normal defines the positive side.</param>
    /// <param name="height">The upper bound on success. For a revolution the bound covers a full turn.</param>
    /// <returns>Whether a finite upper bound was obtained from the supplied support.</returns>
    public static bool TryGetMaximumHeight(FaceReplacementSupport3d face, Plane3d plane, out double height)
    {
        height = default;
        return plane.IsValid && (face.Surface is PlacedRevolutionSurface3d revolution
            ? TryGetRevolutionHeight(revolution, plane, out height)
            : TryGetHull(face, out var hull, allowClosed: true) && TryGetMaximumHeight(hull, plane, out height));
    }

    /// <summary>Finds the base walls contacted by a skin that qualifies for planar-face replacement.</summary>
    /// <param name="opening">The selected base face's zero-based index.</param>
    /// <param name="selected">The opening plane with outward unit normal.</param>
    /// <param name="cutPlanes">All outward wall planes in base-face order for subtraction, or null for addition.</param>
    /// <param name="size">The base size used to scale the separation threshold.</param>
    /// <param name="tolerance">The finite model tolerance from 1e-9 to 0.1, inclusive.</param>
    /// <param name="baseFaces">Base faces in canonical order.</param>
    /// <param name="skinFaces">Matched skin faces in canonical order.</param>
    /// <param name="contacts">Wall indices mapped to skin face indices. An empty result qualifies for direct sewing.</param>
    /// <returns>Whether the supplied support proves separation or admissible wall contact.</returns>
    /// <remarks>For subtraction the base must be bounded by straight loops and the skin must lie inside the convex base.
    /// Face inputs are enumerated until qualification succeeds or a check fails.</remarks>
    public static bool TryGetContacts(int opening, Plane3d selected, IReadOnlyList<Plane3d>? cutPlanes,
        double size, double tolerance, IEnumerable<FaceReplacementSupport3d> baseFaces,
        IEnumerable<FaceReplacementSupport3d> skinFaces, out ImmutableSortedDictionary<int, ImmutableArray<int>> contacts)
    {
        ArgumentNullException.ThrowIfNull(baseFaces);
        ArgumentNullException.ThrowIfNull(skinFaces);
        contacts = ImmutableSortedDictionary<int, ImmutableArray<int>>.Empty;
        if (tolerance is not (>= 1e-9 and <= 0.1) || !selected.IsValid)
            return false;

        var epsilon = double.MaxNumber(size * 1e-9, 1e-9);
        var separation = Math.Min(epsilon, tolerance);
        if (!QualifyBase(baseFaces, selected, cutPlanes, tolerance, separation))
            return false;

        var opposite = selected with { Normal = selected.Normal.Scale(-1) };
        var oppositeOnly = new[] { opposite };
        var strictCutEpsilon = double.MaxNumber(size * 1e-10, 1e-10);
        var walls = new SortedDictionary<int, ImmutableArray<int>.Builder>();
        var edgeCount = 0;
        var index = 0;
        foreach (var face in skinFaces)
        {
            if (face.EdgeCount < 0 || face.EdgeCount > MaximumSkinEdges - edgeCount)
                return false;
            edgeCount += face.EdgeCount;
            if (cutPlanes is null)
            {
                if (!QualifyAddedFace(face, selected, oppositeOnly, separation, epsilon))
                    return false;
            }
            else
            {
                if (!TryGetHull(face, out var hull) || !Inside(hull, cutPlanes, tolerance))
                    return false;
                if (!TryFindCoplanarWall(hull, cutPlanes, epsilon, out var wall) || wall == opening ||
                    (wall is null && !StrictlyInside(face.Surface, hull, cutPlanes, strictCutEpsilon)))
                    return false;
                if (wall is { } contact)
                {
                    if (!walls.TryGetValue(contact, out var faces))
                        walls.Add(contact, faces = ImmutableArray.CreateBuilder<int>());
                    faces.Add(index);
                }
            }
            index++;
        }

        contacts = walls.ToImmutableSortedDictionary(pair => pair.Key, pair => pair.Value.ToImmutable());
        return true;
    }

    private static bool TryFindCoplanarWall(ReadOnlySpan<Point3d> hull, IReadOnlyList<Plane3d> planes,
        double epsilon, out int? wall)
    {
        wall = null;
        for (var i = 0; i < planes.Count; i++)
        {
            if (!Coplanar(hull, planes[i], epsilon))
                continue;
            if (wall is not null)
                return false;
            wall = i;
        }
        return true;
    }

    private static bool QualifyBase(IEnumerable<FaceReplacementSupport3d> baseFaces, Plane3d selected,
        IReadOnlyList<Plane3d>? cutPlanes, double tolerance, double separation)
    {
        var corners = 0;
        foreach (var face in baseFaces)
        {
            if (cutPlanes is null)
            {
                if (!TryGetMaximumHeight(face, selected, out var height) || height > separation)
                    return false;
                continue;
            }
            if (!face.HasLinearLoop || face.Boundary.Length > MaximumWallControls - corners ||
                !TryProject(face.Boundary.Span, out var hull) || !Inside(hull, cutPlanes, tolerance))
                return false;
            corners += hull.Length;
        }
        return cutPlanes is null || corners != 0;
    }

    private static bool QualifyAddedFace(FaceReplacementSupport3d face, Plane3d selected,
        Plane3d[] opposite, double separation, double epsilon)
    {
        if (face.Surface is PlacedRevolutionSurface3d revolution)
            return TryGetRevolutionHeight(revolution, opposite[0], out var back) && back <= separation &&
                TryGetRevolutionHeight(revolution, selected, out var front) && front > epsilon;
        if (!TryGetHull(face, out var hull, allowClosed: true) ||
            !TryGetMaximumHeight(hull, opposite[0], out var height) || height > separation)
            return false;
        return face.Surface is PlanarSurface3d
            ? TryGetMaximumHeight(hull, selected, out height) && height > epsilon
            : StrictlyInside(face.Surface, hull, opposite, epsilon);
    }

    private static bool TryGetHull(FaceReplacementSupport3d face, out Point3d[] hull, bool allowClosed = false)
    {
        hull = [];
        return face.Surface switch
        {
            PlanarSurface3d => TryProject(face.Boundary.Span, out hull),
            HomogeneousBSplineSurface spline => TryProject(spline.ControlPoints, out hull) &&
                (allowClosed || !face.Closed && SplineClosure.GetClosedAxes(spline) == (false, false)),
            BSplineSurface spline => TryReadWeighted(spline.ControlPoints, spline.Weights, out hull) &&
                (allowClosed || !face.Closed && SplineClosure.GetClosedAxes(spline) == (false, false)),
            _ => false,
        };
    }

    internal static bool TryProject(ReadOnlySpan<HomogeneousPoint3d> controls, out Point3d[] hull)
    {
        hull = [];
        if (controls.Length is < 1 or > MaximumControls)
            return false;
        var points = new Point3d[controls.Length];
        for (var i = 0; i < controls.Length; i++)
            if (!(controls[i].Weight > MinimumWeight) || !controls[i].TryGetCartesianPoint(out points[i]))
                return false;
        hull = points;
        return true;
    }

    private static bool TryReadWeighted(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights, out Point3d[] hull)
    {
        hull = [];
        if (controls.Length is < 1 or > MaximumControls)
            return false;
        for (var i = 0; i < weights.Length; i++)
            if (!(weights[i] > MinimumWeight) || !controls[i].OffsetFrom(default).Scale(weights[i]).IsFinite)
                return false;
        hull = controls.ToArray();
        return true;
    }

    private static bool TryGetRevolutionHeight(PlacedRevolutionSurface3d face, Plane3d plane, out double height)
    {
        height = default;
        if (!TryGetProfileHull(face.Profile, out var hull))
            return false;
        var normal = plane.Normal;
        var map = face.Placement;
        var pullback = new Vector3d(normal.Dot(map.XAxis), normal.Dot(map.YAxis), normal.Dot(map.ZAxis));
        var axis = face.UnitAxis;
        var parallel = pullback.Dot(axis);
        var radial = pullback.Subtract(axis.Scale(parallel)).Length;
        var offset = Height(plane, map.Origin) + face.AxisOrigin.OffsetFrom(default).Dot(pullback);
        var maximum = double.NegativeInfinity;
        foreach (var point in hull)
        {
            var difference = point.OffsetFrom(face.AxisOrigin);
            var axial = difference.Dot(axis);
            var value = offset + axial * parallel + difference.Subtract(axis.Scale(axial)).Length * radial;
            if (!double.IsFinite(value))
                return false;
            maximum = Math.Max(maximum, value);
        }
        height = maximum;
        return true;
    }

    private static bool TryGetProfileHull(ICurve3d profile, out Point3d[] hull)
    {
        hull = [];
        if (profile is HomogeneousBSplineCurve homogeneous)
            return TryProject(homogeneous.ControlPoints, out hull);
        if (profile is LineSegment3d line)
        {
            hull = [line.Start, line.End];
            return true;
        }
        try
        {
            var spline = profile switch
            {
                BSplineCurve curve => curve,
                Circle3d circle => circle.ToBSplineCurve(),
                Ellipse3d ellipse => ellipse.ToBSplineCurve(),
                Polyline3d polyline => polyline.ToBSplineCurve(),
                Parabola3d parabola => parabola.ToBSplineCurve(),
                _ => null,
            };
            return spline is not null && TryReadWeighted(spline.ControlPoints, spline.Weights, out hull);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryGetMaximumHeight(ReadOnlySpan<Point3d> hull, Plane3d plane, out double height)
    {
        height = default;
        var maximum = double.NegativeInfinity;
        foreach (var point in hull)
        {
            var value = Height(plane, point);
            if (!double.IsFinite(value))
                return false;
            maximum = Math.Max(maximum, value);
        }
        height = maximum;
        return true;
    }

    internal static bool Inside(ReadOnlySpan<Point3d> hull, IReadOnlyList<Plane3d> planes, double tolerance)
    {
        if (hull.IsEmpty || !double.IsFinite(tolerance))
            return false;
        foreach (var plane in planes)
        {
            if (!plane.IsValid)
                return false;
            foreach (var point in hull)
            {
                var height = Height(plane, point);
                if (!double.IsFinite(height) || height > tolerance)
                    return false;
            }
        }
        return true;
    }

    internal static bool Coplanar(ReadOnlySpan<Point3d> hull, Plane3d plane, double tolerance)
    {
        if (hull.IsEmpty || !double.IsFinite(tolerance))
            return false;
        foreach (var point in hull)
            if (!(Math.Abs(Height(plane, point)) <= tolerance))
                return false;
        return true;
    }

    internal static bool StrictlyInside(ISurface3d surface, ReadOnlySpan<Point3d> hull,
        IReadOnlyList<Plane3d> planes, double epsilon)
    {
        if (!(epsilon >= 0 && double.IsFinite(epsilon)))
            return false;
        switch (surface)
        {
            case HomogeneousBSplineSurface spline:
                return EverySpanDeparts(hull, spline.KnotsU, spline.KnotsV, spline.DegreeU, spline.DegreeV, planes, epsilon);
            case BSplineSurface spline:
                return EverySpanDeparts(hull, spline.KnotsU, spline.KnotsV, spline.DegreeU, spline.DegreeV, planes, epsilon);
            default:
                foreach (var plane in planes)
                    if (!AnyBelow(hull, plane, epsilon))
                        return false;
                return true;
        }
    }

    private static bool EverySpanDeparts(ReadOnlySpan<Point3d> hull, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV,
        int degreeU, int degreeV, IReadOnlyList<Plane3d> planes, double epsilon)
    {
        var countV = knotsV.Length - degreeV - 1;
        if ((long)(knotsU.Length - degreeU - 1) * countV != hull.Length)
            return false;
        var uSpans = ActiveSpans(knotsU, degreeU);
        var vSpans = ActiveSpans(knotsV, degreeV);
        var work = (double)uSpans.Count * vSpans.Count * planes.Count * (degreeU + 1) * (degreeV + 1);
        if (uSpans.Count == 0 || vSpans.Count == 0 || work > MaximumSpanChecks)
            return false;

        foreach (var u in uSpans)
            foreach (var v in vSpans)
                foreach (var plane in planes)
                {
                    var departs = false;
                    for (var i = u - degreeU; i <= u && !departs; i++)
                        departs = AnyBelow(hull.Slice(i * countV + v - degreeV, degreeV + 1), plane, epsilon);
                    if (!departs)
                        return false;
                }
        return true;
    }

    private static List<int> ActiveSpans(ReadOnlySpan<double> knots, int degree)
    {
        var active = new List<int>();
        for (var i = degree; i < knots.Length - degree - 1; i++)
            if (knots[i + 1] > knots[i])
                active.Add(i);
        return active;
    }

    private static bool AnyBelow(ReadOnlySpan<Point3d> points, Plane3d plane, double epsilon)
    {
        foreach (var point in points)
            if (Height(plane, point) < -epsilon)
                return true;
        return false;
    }

    private static double Height(Plane3d plane, Point3d point) => point.OffsetFrom(plane.Origin).Dot(plane.Normal);
}
