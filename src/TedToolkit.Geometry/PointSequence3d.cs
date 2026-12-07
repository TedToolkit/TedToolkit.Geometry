// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts ordered PointSequence area and winding in geom/point_set.rs.

namespace TedToolkit.Geometry;

/// <summary>The relationship of a spatial point to a closed point sequence.</summary>
public enum PointSequenceLocation
{
    /// <summary>The winding does not identify a single interior or exterior.</summary>
    Indeterminate,
    /// <summary>The point projects into the sequence's interior.</summary>
    Inside,
    /// <summary>The point is outside the bounds or winding of the sequence.</summary>
    Outside,
    /// <summary>The point is within tolerance of a sequence vertex or segment.</summary>
    Boundary,
}

/// <summary>An immutable ordered set of points with a fitted or supplied projection frame.</summary>
public sealed class PointSequence3d
{
    private readonly Point3d[] _points;
    private readonly Vector3d _x;
    private readonly Vector3d _y;

    /// <summary>Copies and prepares the points for area and containment queries.</summary>
    /// <param name="points">Finite positions in traversal order. A closing duplicate is optional.</param>
    /// <param name="isClosed">Whether the last point connects back to the first for containment.</param>
    /// <param name="tolerance">A finite distance tolerance. Its magnitude controls fitting and boundary queries.</param>
    /// <param name="planeNormal">An optional finite nonzero normal that establishes the projection plane.</param>
    /// <exception cref="ArgumentException">A point or supplied direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The fitted frame could not be represented.</exception>
    public PointSequence3d(ReadOnlySpan<Point3d> points, bool isClosed, double tolerance = 1e-12, Vector3d? planeNormal = null)
    {
        if (!double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (planeNormal is { } normal && !normal.TryNormalizeDirection(out _))
            throw new ArgumentException("The projection normal must be finite and nonzero.", nameof(planeNormal));
        _points = points.ToArray();
        Tolerance = Math.Abs(tolerance);
        IsClosed = isClosed;
        var bounds = Bounds3d.Empty;
        foreach (var point in _points)
        {
            if (!point.IsFinite)
                throw new ArgumentException("Sequence points must be finite.", nameof(points));
            bounds = bounds.Include(point);
        }
        Bounds = bounds;
        if (!PointSetFitting.TryGetPointSetAxes(_points, Tolerance, null, planeNormal, out var axes, out _))
            throw new ArithmeticException("The point sequence could not define a finite projection frame.");
        (_x, _y, Normal) = axes;
    }

    /// <summary>Gets the original vertices in traversal order.</summary>
    public ReadOnlySpan<Point3d> Points => _points;

    /// <summary>Gets whether containment uses the closing segment.</summary>
    public bool IsClosed { get; }

    /// <summary>Gets the nonnegative fitting and boundary tolerance.</summary>
    public double Tolerance { get; }

    /// <summary>Gets the finite coordinate bounds of all points, or empty bounds for an empty sequence.</summary>
    public Bounds3d Bounds { get; }

    /// <summary>Gets the unit normal of the projection plane.</summary>
    public Vector3d Normal { get; }

    /// <summary>Gets the oriented area projected onto the sequence plane, including the closing segment.</summary>
    /// <returns>False for an empty sequence or an area outside the finite range.</returns>
    public bool TryGetSignedArea(out double area)
    {
        area = 0;
        if (_points.Length == 0)
            return false;
        var projected = PlanarGeometry.SignedPolygonArea(_points, Normal);
        if (!double.IsFinite(projected))
            return false;
        area = projected;
        return true;
    }

    /// <summary>Classifies a point using the winding in the sequence plane and spatial boundary distances.</summary>
    /// <remarks>Open sequences classify every finite point as outside. A closed sequence first checks the
    /// tolerance-expanded spatial bounds. Multiple winding around the point is indeterminate.</remarks>
    /// <exception cref="ArgumentException">The test point is nonfinite.</exception>
    public PointSequenceLocation Classify(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite test point is required.", nameof(point));
        if (!IsClosed || _points.Length == 0 || !Bounds.Contains(point, Tolerance))
            return PointSequenceLocation.Outside;

        var previous = _points[^1];
        var prior = Project(previous.OffsetFrom(point));
        var winding = 0L;
        foreach (var current in _points)
        {
            var offset = current.OffsetFrom(point);
            if (offset.Length <= Tolerance)
                return PointSequenceLocation.Boundary;
            var projected = Project(offset);
            if (!IsFinite(prior) || !IsFinite(projected))
                return PointSequenceLocation.Indeterminate;
            var delta = Quadrant(projected) - Quadrant(prior);
            if (delta != 0)
            {
                if (new LineSegment3d(previous, current).Contains(point, Tolerance, out _, out _))
                    return PointSequenceLocation.Boundary;
                winding += delta switch
                {
                    1 or -3 => 1,
                    -1 or 3 => -1,
                    _ => CrossSign(prior, projected) > 0 ? 2 : -2,
                };
            }
            previous = current;
            prior = projected;
        }
        return Math.Abs(winding) switch
        {
            <= 1 => PointSequenceLocation.Outside,
            >= 3 and <= 5 => PointSequenceLocation.Inside,
            _ => PointSequenceLocation.Indeterminate,
        };
    }

    private Point2d Project(Vector3d vector) => new(vector.Dot(_x), vector.Dot(_y));

    private static bool IsFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);

    private static int Quadrant(Point2d point) => point.X > 0 ? (point.Y > 0 ? 0 : 3) : (point.Y > 0 ? 1 : 2);

    private static double CrossSign(Point2d first, Point2d second) =>
        ScaledNumber.DifferenceOfProducts(ScaledNumber.From(first.X), ScaledNumber.From(second.Y),
            ScaledNumber.From(first.Y), ScaledNumber.From(second.X)).Significand;
}
