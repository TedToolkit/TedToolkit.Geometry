// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Constructs the convex planar offset boundary for the difference in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep BuildPlanarCell(PlanarCellSupport[] supports, Point3d origin, double distance, double tolerance,
        double resolution, CancellationToken cancellationToken, List<int>? emittedSupports = null,
        PlanarSurface3d?[]? authoredCharts = null)
    {
        var planes = Array.ConvertAll(supports, plane => plane.IsStationary ? plane : plane with { Level = plane.Level + distance });
        var vertices = IntersectShellPlanes(planes, resolution, cancellationToken);
        if (vertices.Count < 4)
            throw new InvalidOperationException("The offset planes leave no three-dimensional cell.");
        var boundary = new SolidBoundary(tolerance);
        foreach (var vertex in vertices)
            boundary.AddVertex(origin.Along(vertex, 1));

        for (var slot = 0; slot < planes.Length; slot++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var support = planes[slot];
            var rim = new List<int>();
            var middle = default(Vector3d);
            for (var i = 0; i < vertices.Count; i++)
            {
                if (Math.Abs(support.Normal.Dot(vertices[i]) - support.Level) > resolution)
                    continue;
                rim.Add(i);
                middle = middle.Add(vertices[i]);
            }
            // An inward offset can make a supporting face redundant.
            if (rim.Count < 3)
                continue;

            middle = middle.Divide(rim.Count);
            var normal = support.Normal;
            middle = middle.Add(normal.Scale(support.Level - normal.Dot(middle)));
            var reference = Math.Abs(normal.X) < .75 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            if (!reference.Cross(normal).TryNormalizeDirection(out var xAxis))
                throw new ArithmeticException("The shell support could not be parameterized.");
            var yAxis = normal.Cross(xAxis);
            var plane = new PlanarSurface3d(origin.Along(middle, 1), xAxis, yAxis);
            var polygon = rim.Select(index =>
            {
                var delta = vertices[index].Subtract(middle);
                return (Vertex: new BrepVertexId(index), Uv: new Point3d(delta.Dot(xAxis), delta.Dot(yAxis), 0));
            }).OrderBy(corner => Math.Atan2(corner.Uv.Y, corner.Uv.X)).ToArray();
            var firstSideIsReversed = false;
            var chartCenter = default(Point2d);
            if (authoredCharts?[slot] is { } authored)
            {
                plane = authored;
                chartCenter = plane.GetParameters(origin.Along(middle, 1));
                firstSideIsReversed = normal.Dot(plane.Normal) < 0;
                if (firstSideIsReversed)
                    Array.Reverse(polygon);
                for (var i = 0; i < polygon.Length; i++)
                {
                    var corner = polygon[i].Vertex;
                    var uv = plane.GetParameters(origin.Along(vertices[corner.Index], 1));
                    polygon[i] = (corner, new(uv.X, uv.Y, 0));
                }
            }
            var domain = Bounds2d.Empty;
            var loop = new BrepEdgeUse[polygon.Length];
            var twiceArea = 0d;
            for (var i = 0; i < polygon.Length; i++)
            {
                var a = polygon[i];
                var b = polygon[(i + 1) % polygon.Length];
                domain = domain.Include(new(a.Uv.X, a.Uv.Y));
                twiceArea += (a.Uv.X - chartCenter.X) * (b.Uv.Y - chartCenter.Y) - (a.Uv.Y - chartCenter.Y) * (b.Uv.X - chartCenter.X);
                loop[i] = boundary.LineUse(a.Vertex, b.Vertex, a.Uv, b.Uv);
            }
            if (!(twiceArea > resolution * Math.Max(domain.Width, domain.Height)) || !double.IsFinite(twiceArea))
                throw new InvalidOperationException("The offset collapsed a wall polygon.");
            boundary.AddPlanarFace(plane, domain, [loop], firstSideIsReversed);
            emittedSupports?.Add(slot);
        }

        var cell = boundary.Build();
        if (!cell.IsManifoldSolid || cell.GetShellVolumeSign(new BrepShellId(0)) <= 0)
            throw new InvalidOperationException("The offset planes do not meet in a closed solid.");
        return cell;
    }

    private static List<Vector3d> IntersectShellPlanes(PlanarCellSupport[] planes, double resolution, CancellationToken cancellationToken)
    {
        var vertices = new List<Vector3d>();
        for (var i = 0; i < planes.Length - 2; i++)
            for (var j = i + 1; j < planes.Length - 1; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var first = planes[i];
                var second = planes[j];
                var cross = first.Normal.Cross(second.Normal);
                for (var k = j + 1; k < planes.Length; k++)
                {
                    var third = planes[k];
                    var determinant = cross.Dot(third.Normal);
                    if (Math.Abs(determinant) <= Math.ScaleB(1, -44))
                        continue;
                    var vertex = second.Normal.Cross(third.Normal).Scale(first.Level)
                        .Add(third.Normal.Cross(first.Normal).Scale(second.Level))
                        .Add(cross.Scale(third.Level)).Divide(determinant);
                    if (!vertex.IsFinite)
                        throw new ArithmeticException("A shell plane intersection exceeded the coordinate range.");
                    if (planes.Any(plane => plane.Normal.Dot(vertex) - plane.Level > resolution) ||
                        vertices.Exists(previous => vertex.Subtract(previous).Length <= resolution))
                        continue;
                    vertices.Add(vertex);
                }
            }
        return vertices;
    }
}
