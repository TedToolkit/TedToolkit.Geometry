// Adapts ball_corner_edge_geom and fan_centre in SolidCore's blend/blend_corner/ball.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds an open shell of exact spherical patches bounded by a convex loop of minor great-circle arcs.</summary>
    /// <param name="center">The finite sphere center.</param>
    /// <param name="radius">The finite positive sphere radius.</param>
    /// <param name="contactDirections">At least three directions in cyclic boundary order. Either winding is accepted.</param>
    /// <param name="corner">The connected shell with shared interior edges, on success.</param>
    /// <param name="inwardNormals">Whether the face normals point towards the sphere center.</param>
    /// <returns>False if the contacts do not define a strictly convex loop or a required patch cannot be constructed.</returns>
    /// <exception cref="ArgumentException">The center is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius is nonpositive or nonfinite.</exception>
    public static bool TryCreateBallCorner(Point3d center, double radius, ReadOnlySpan<Vector3d> contactDirections,
        [NotNullWhen(true)] out Brep? corner, bool inwardNormals = false)
    {
        if (!center.IsFinite)
            throw new ArgumentException("The sphere center must be finite.", nameof(center));
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(radius));
        corner = null;
        if (contactDirections.Length < 3)
            return false;

        var directions = new Vector3d[contactDirections.Length];
        for (var i = 0; i < directions.Length; i++)
        {
            if (!contactDirections[i].TryNormalizeDirection(out directions[i]))
                return false;
        }
        if (!IsConvexBallBoundary(directions))
            return false;

        var pole = directions[0];
        var usesInteriorPole = false;
        var faces = new List<(BSplineSurface Surface, int Start, int End)>(directions.Length - 2);
        for (var i = 1; i < directions.Length - 1; i++)
        {
            if (TryAddPatch(i, i + 1))
                continue;
            if (directions.Length != 3 || !TryFindBallFanPole(directions, out pole))
                return false;

            // The opposite boundary of a wide triangle can exceed a single projected arc.
            // Making all three patches from the same interior pole gives each shared edge the same V parameter.
            usesInteriorPole = true;
            if (!TryAddPatch(0, 1) || !TryAddPatch(1, 2) || !TryAddPatch(2, 0))
                return false;
        }

        var boundary = new SolidBoundary();
        var vertices = new BrepVertexId[directions.Length];
        for (var i = 0; i < directions.Length; i++)
            vertices[i] = boundary.AddVertex(center.Along(directions[i], radius));
        var poleVertex = usesInteriorPole ? boundary.AddVertex(center.Along(pole, radius)) : vertices[0];
        var radialEdges = new Dictionary<BrepVertexId, BrepEdgeId>();
        var label = new BallPatchLabel(center, radius);
        foreach (var (surface, start, end) in faces)
            AddSphericalTriangleFace(boundary, surface, label, poleVertex, vertices[start], vertices[end],
                poleAtEnd: false, radialEdges: radialEdges);
        corner = boundary.Build(closed: false);
        return true;

        bool TryAddPatch(int start, int end)
        {
            if (!BSplineSurface.TryCreateSphericalTriangle(center, radius, pole, directions[start], directions[end], out var surface) ||
                !TryReadSphericalTriangleOrientation(surface, center, out var inward))
                return false;
            faces.Add(inward == inwardNormals ? (surface, start, end) : (surface.ReverseU(), end, start));
            return true;
        }
    }

    private static bool IsConvexBallBoundary(ReadOnlySpan<Vector3d> directions)
    {
        const double angularTolerance = 1e-12;
        var winding = 0;
        for (var i = 0; i < directions.Length; i++)
        {
            var next = (i + 1) % directions.Length;
            var normal = directions[i].Cross(directions[next]);
            var length = normal.Length;
            if (length <= angularTolerance)
                return false;
            normal = normal.Divide(length);
            for (var j = 0; j < directions.Length; j++)
            {
                if (j == i || j == next)
                    continue;
                var side = normal.Dot(directions[j]);
                if (Math.Abs(side) <= angularTolerance)
                    return false;
                winding = winding == 0 ? Math.Sign(side) : winding;
                if (winding * side < 0)
                    return false;
            }
        }
        return true;
    }

    private static bool TryFindBallFanPole(ReadOnlySpan<Vector3d> directions, out Vector3d pole)
    {
        var a = directions[0];
        var b = directions[1];
        var c = directions[2];
        if (!b.Subtract(a).Cross(c.Subtract(a)).TryNormalizeDirection(out pole))
            return false;
        if (pole.Dot(a) < 0)
            pole = pole.Scale(-1);
        var turn = a.Dot(b.Cross(c));
        const double effectiveZero = 1e-12;
        return pole.Dot(a.Cross(b)) * turn > effectiveZero &&
               pole.Dot(b.Cross(c)) * turn > effectiveZero &&
               pole.Dot(c.Cross(a)) * turn > effectiveZero;
    }
}
