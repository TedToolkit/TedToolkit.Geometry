// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the polygon area normal and taper wall continuation in SolidCore.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private sealed record OrthogonalDraftLoop(Point3d[] Vertices, Vector3d[] Directions, Vector3d Normal);

    private static OrthogonalDraftLoop? ReadConcaveOrthogonalDraftLoop(ReadOnlySpan<BSplineCurve> curves)
    {
        if (curves.Length < 6)
            return null;
        var vertices = new Point3d[curves.Length];
        var directions = new Vector3d[curves.Length];
        var axes = 0;
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            if (curve is not { Degree: 1, ControlPoints.Length: 2, Weights.Length: 0 })
                return null;
            var start = curve.ControlPoints[0];
            var end = curve.ControlPoints[1];
            if (end != curves[(i + 1) % curves.Length].ControlPoints[0])
                return null;
            var x = end.X.CompareTo(start.X);
            var y = end.Y.CompareTo(start.Y);
            var z = end.Z.CompareTo(start.Z);
            var axis = (x == 0 ? 0 : 1) | (y == 0 ? 0 : 2) | (z == 0 ? 0 : 4);
            if (axis is not (1 or 2 or 4))
                return null;
            axes |= axis;
            vertices[i] = start;
            directions[i] = new(x, y, z);
        }
        if (axes is not (3 or 5 or 6))
            return null;

        // The fan is measured from a local origin, so a distant part origin does not affect its sign.
        var origin = new RoundedVector3d(vertices[0]);
        var area = default(RoundedVector3d);
        for (var i = 1; i < vertices.Length - 1; i++)
            area += (new RoundedVector3d(vertices[i]) - origin).Cross(new RoundedVector3d(vertices[i + 1]) - origin);
        var component = axes == 3 ? area.Z : axes == 5 ? area.Y : area.X;
        if (!component.IsFinite || !(component.Low > 0 || component.High < 0))
            return null;
        var sign = component.Low > 0 ? 1 : -1;
        Vector3d normal = axes == 3 ? new(0, 0, sign) : axes == 5 ? new(0, sign, 0) : new(sign, 0, 0);
        var concave = false;
        for (var i = 0; i < directions.Length; i++)
        {
            var turn = directions[i].Cross(directions[(i + 1) % directions.Length]).Dot(normal);
            if (turn == 0)
                return null;
            concave |= turn < 0;
        }
        return concave && DraftSegmentsAreSeparated(vertices, 0) ? new(vertices, directions, normal) : null;
    }

    private static BSplineCurve[]? ReadOrthogonalDraftMiter(OrthogonalDraftLoop polygon, double height, double inset,
        double tolerance)
    {
        var vertices = polygon.Vertices;
        var localMovement = ((RoundedInterval)Math.Abs(inset)).TightMultiply(2).TightAdd(tolerance).High;
        var scale = vertices.Max(point => point.MaximumMagnitude) + Math.Abs(height) + Math.Abs(inset);
        if (!(Math.Abs(height) > tolerance && double.IsFinite(localMovement) &&
            CertifiedGeometry.Gamma(16) * scale <= tolerance / 64) || !DraftSegmentsAreSeparated(vertices, localMovement))
            return null;

        var far = new Point3d[vertices.Length];
        for (var i = 0; i < vertices.Length; i++)
        {
            var next = (i + 1) % vertices.Length;
            var edge = new RoundedVector3d(vertices[next]) - new RoundedVector3d(vertices[i]);
            if (!(edge.ScaledLength().Low > localMovement))
                return null;
            var previous = (i + vertices.Length - 1) % vertices.Length;
            var inwardA = polygon.Normal.Cross(polygon.Directions[previous]);
            var inwardB = polygon.Normal.Cross(polygon.Directions[i]);
            // Two perpendicular shifted lines meet at this translated vertex at every height.
            far[i] = vertices[i].Along(inwardA.Add(inwardB), inset);
            if (!far[i].IsFinite)
                return null;
        }
        var sections = new BSplineCurve[vertices.Length];
        for (var i = 0; i < sections.Length; i++)
            sections[i] = ProfileLine(far[i], far[(i + 1) % sections.Length]);
        return sections;
    }

    private static bool DraftSegmentsAreSeparated(Point3d[] vertices, double clearance)
    {
        var bounds = new Bounds3d[vertices.Length];
        for (var i = 0; i < bounds.Length; i++)
            bounds[i] = new(vertices[i], vertices[(i + 1) % vertices.Length]);

        // A corner moves by at most the draft offset in either coordinate. These disjoint
        // boxes and the remaining edge lengths rule out intermediate topology changes.
        for (var i = 0; i < bounds.Length; i++)
        for (var j = i + 2; j < bounds.Length; j++)
        {
            if (i == 0 && j == bounds.Length - 1)
                continue;
            var a = bounds[i];
            var b = bounds[j];
            if (!Apart(a.Min.X, a.Max.X, b.Min.X, b.Max.X) && !Apart(a.Min.Y, a.Max.Y, b.Min.Y, b.Max.Y) &&
                !Apart(a.Min.Z, a.Max.Z, b.Min.Z, b.Max.Z))
                return false;
        }
        return true;

        bool Apart(double aMin, double aMax, double bMin, double bMax) =>
            ((RoundedInterval)bMin).TightSubtract(aMax).Low > clearance ||
            ((RoundedInterval)aMin).TightSubtract(bMax).Low > clearance;
    }
}
