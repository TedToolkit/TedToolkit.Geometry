// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the indexed loop winding and face membership in query/poly.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>The position of a point relative to a polygon loop.</summary>
public enum PolygonLoopPointLocation
{
    /// <summary>The loop cannot define the requested projection.</summary>
    Indeterminate,
    /// <summary>The projected point is in the interior.</summary>
    Inside,
    /// <summary>The point is outside the loop's extent or projected interior.</summary>
    Outside,
    /// <summary>The point is within tolerance of a boundary segment in space.</summary>
    Boundary,
}

/// <summary>The coordinate plane used for the loop winding test.</summary>
public enum PolygonLoopProjection
{
    /// <summary>Use a frame derived from the loop edges and the face normal when available.</summary>
    LoopPlane,
    /// <summary>Use the world XY coordinates.</summary>
    WorldXY,
}

public sealed partial class PolygonBrep
{
    /// <summary>Classifies a point against one of a face's indexed loops.</summary>
    /// <param name="face">The ordinary face index.</param>
    /// <param name="loop">The loop index within the face.</param>
    /// <param name="point">A finite point in model space.</param>
    /// <param name="projection">The plane used to count the winding.</param>
    /// <param name="tolerance">The finite nonnegative spatial boundary tolerance, or the face tolerance by default.</param>
    /// <remarks>Points beyond the loop bounds by more than ten tolerances are outside.
    /// Within those bounds, the winding classifies the projection, and the distance to a boundary edge is measured in space.
    /// Edge uses sharing a radial cycle with another occurrence in the same loop are skipped.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An index, projection, or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    public PolygonLoopPointLocation ClassifyLoopPoint(int face, int loop, Point3d point,
        PolygonLoopProjection projection = PolygonLoopProjection.LoopPlane, double? tolerance = null)
    {
        var uses = GetLoopEdgeUses(face, loop);
        var boundaryTolerance = tolerance ?? Faces[face].Tolerance;
        ValidateLoopQuery(point, projection, boundaryTolerance);
        return ClassifyLoopPoint(uses, point, projection, boundaryTolerance);
    }

    /// <summary>Tests whether a point meets the outer loop and hole constraints of an indexed face.</summary>
    /// <remarks>The first loop must contain the projected point or have it on its boundary.
    /// The point must be outside the interior of each subsequent loop.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face index or projection is invalid.</exception>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    public bool ContainsFacePoint(int face, Point3d point, PolygonLoopProjection projection = PolygonLoopProjection.LoopPlane)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        var tolerance = Faces[face].Tolerance;
        ValidateLoopQuery(point, projection, tolerance);
        return ContainsLoopSequence([face], point, projection, tolerance);
    }

    /// <summary>Tests whether a point meets the loop constraints of a composite in member and loop order.</summary>
    /// <remarks>The first loop supplies the exterior and each later loop supplies a hole. An empty composite has
    /// no loop constraints. All loops use the face tolerance captured when the composite was created.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The composite index or projection is invalid.</exception>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    public bool ContainsCompositePoint(PolygonBrepCompositeFaceId composite, Point3d point,
        PolygonLoopProjection projection = PolygonLoopProjection.LoopPlane)
    {
        var group = GetComposite(composite);
        ValidateLoopQuery(point, projection, group.Tolerance);
        return ContainsLoopSequence(group.Members.AsSpan(), point, projection, group.Tolerance);
    }

    private bool ContainsLoopSequence(ReadOnlySpan<int> faces, Point3d point, PolygonLoopProjection projection, double tolerance)
    {
        var first = true;
        foreach (var face in faces)
            foreach (var (start, length) in _loopRanges[face])
            {
                var location = ClassifyLoopPoint(EdgeUses.AsSpan(start, length), point, projection, tolerance);
                if (first ? location is not (PolygonLoopPointLocation.Inside or PolygonLoopPointLocation.Boundary)
                    : location == PolygonLoopPointLocation.Inside)
                    return false;
                first = false;
            }
        return true;
    }

    private PolygonLoopPointLocation ClassifyLoopPoint(ReadOnlySpan<PolygonBrepEdgeUse> uses, Point3d point,
        PolygonLoopProjection projection, double tolerance)
    {
        var bounds = Bounds3d.Empty;
        foreach (var use in uses)
            bounds = bounds.Include(Vertices[use.StartVertex]);
        if (!bounds.Contains(point, 10 * tolerance))
            return PolygonLoopPointLocation.Outside;

        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        if (projection == PolygonLoopProjection.LoopPlane && !TryGetLoopAxes(uses, bounds.Size.Length / 10000, out x, out y))
            return PolygonLoopPointLocation.Indeterminate;

        var turn = 0L;
        foreach (var use in uses)
        {
            if (HasRadialInSameLoop(use))
                continue;
            var start = Vertices[use.StartVertex];
            var end = Vertices[use.EndVertex];
            if (new LineSegment3d(start, end).Contains(point, tolerance, out _, out _))
                return PolygonLoopPointLocation.Boundary;

            var a = start.OffsetFrom(point);
            var b = end.OffsetFrom(point);
            var first = new Point2d(a.Dot(x), a.Dot(y));
            var second = new Point2d(b.Dot(x), b.Dot(y));
            if (!(double.IsFinite(first.X) && double.IsFinite(first.Y) && double.IsFinite(second.X) && double.IsFinite(second.Y)))
                return PolygonLoopPointLocation.Indeterminate;
            var change = Quadrant(second) - Quadrant(first);
            turn += change switch
            {
                3 => -1,
                -3 => 1,
                2 or -2 when CrossesPositiveX(first, second) => -change,
                _ => change,
            };
        }
        return Math.Abs(turn) > 2 ? PolygonLoopPointLocation.Inside : PolygonLoopPointLocation.Outside;
    }

    private bool TryGetLoopAxes(ReadOnlySpan<PolygonBrepEdgeUse> uses, double minimumLength, out Vector3d x, out Vector3d y)
    {
        x = default;
        y = default;
        var origin = Vertices[uses[0].StartVertex];
        var index = 0;
        for (; index < uses.Length; index++)
        {
            var leg = Vertices[uses[index].EndVertex].OffsetFrom(origin);
            if (leg.Length > minimumLength && leg.TryNormalizeDirection(out x))
                break;
        }
        if (index == uses.Length)
            return false;
        if (TryGetFaceNormal(uses[0].Face, out var normal) && normal.Direction.Cross(x).TryNormalizeDirection(out y))
            return true;

        foreach (var use in uses[(index + 1)..])
        {
            var cross = x.Cross(Vertices[use.EndVertex].OffsetFrom(origin));
            if (cross.Length > minimumLength && cross.TryNormalizeDirection(out var z))
                return z.Cross(x).TryNormalizeDirection(out y);
        }
        return false;
    }

    private bool HasRadialInSameLoop(PolygonBrepEdgeUse use)
    {
        // The radial cycle can include multiple uses of this edge from the same face and loop.
        foreach (var index in _edgeRings[use.Edge])
        {
            var radial = EdgeUses[index];
            if (radial.Face == use.Face && radial.Loop == use.Loop && radial.NextInLoop != use.NextInLoop)
                return true;
        }
        return false;
    }

    private static int Quadrant(Point2d point) => point.X > 0 ? (point.Y > 0 ? 0 : 3) : (point.Y > 0 ? 1 : 2);

    private static bool CrossesPositiveX(Point2d first, Point2d second)
    {
        // The cross product's sign relative to the Y span gives the sign of the X intercept.
        var cross = ScaledNumber.DifferenceOfProducts(ScaledNumber.From(first.X), ScaledNumber.From(second.Y),
            ScaledNumber.From(second.X), ScaledNumber.From(first.Y)).Significand;
        return second.Y > first.Y ? cross > 0 : cross < 0;
    }

    private static void ValidateLoopQuery(Point3d point, PolygonLoopProjection projection, double tolerance)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite point is required.", nameof(point));
        if (projection is not (PolygonLoopProjection.LoopPlane or PolygonLoopProjection.WorldXY))
            throw new ArgumentOutOfRangeException(nameof(projection));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
