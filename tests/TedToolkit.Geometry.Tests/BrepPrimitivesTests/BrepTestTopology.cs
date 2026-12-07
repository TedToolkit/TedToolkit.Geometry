using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal static class BrepTestTopology
{
    internal static Brep CreateWire(BSplineCurve curve, ParameterInterval interval) =>
        NewBody([new(curve.Evaluate(interval.Min)), new(curve.Evaluate(interval.Max))],
            [new(curve, interval, new(0), new(1))], [], [], [NewShell(new(0), [], [new(0)])], [NewRegion(true, [new(0)], true)]);

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    internal static extern Brep NewBody(BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops, BrepFace[] faces,
        BrepShell[] shells, BrepRegion[] regions);

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    internal static extern BrepShell NewShell(BrepRegionId region, BrepFaceUse[] faces, BrepEdgeId[] wireEdges);

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    internal static extern BrepRegion NewRegion(bool isExterior, BrepShellId[] shells, bool isVoid);

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    internal static extern BrepLoop NewLoop(BrepEdgeUse[] edges);

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    internal static extern BrepFace NewFace(BSplineSurface surface, BrepLoopId[] loops);

    internal static Brep AddExteriorComponent(Brep body, Point3d[] points)
    {
        var vertices = body.Vertices.ToArray().Concat(points.Select(position => new BrepVertex(position))).ToArray();
        var edges = body.Edges.ToArray();
        BrepEdgeId[] wires = [];
        if (points.Length == 2)
        {
            wires = [new(edges.Length)];
            var edge = new BrepEdge(new LineSegment3d(points[0], points[1]), new(0, 1),
                new(body.Vertices.Length), new(body.Vertices.Length + 1));
            edges = [.. edges, edge];
        }
        var regions = body.Regions.ToArray();
        var exterior = Array.FindIndex(regions, region => region.IsExterior);
        regions[exterior] = NewRegion(true, [.. regions[exterior].Shells, new(body.Shells.Length)], true);
        var shell = NewShell(new(exterior), [], wires);
        return NewBody(vertices, edges, body.Loops.ToArray(), body.Faces.ToArray(),
            [.. body.Shells, shell], regions);
    }

    internal static Brep CreateTrimmedPatch()
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var controls = (from u in Enumerable.Range(0, 3) from v in Enumerable.Range(0, 3)
            select new Point3d(u / 2d, v / 2d, u == 1 && v == 1 ? 4 : 0)).ToArray();
        var surface = new BSplineSurface(2, 2, controls, knots, knots);
        Point2d[] corners = [new(.05, .2), new(.25, .2), new(.25, .8), new(.05, .8)];
        var vertices = corners.Select(uv => new BrepVertex(At(uv))).ToArray();
        var edges = new BrepEdge[4];
        var uses = new BrepEdgeUse[4];
        for (var i = 0; i < 4; i++)
        {
            var next = (i + 1) % 4;
            var a = corners[i];
            var b = corners[next];
            var start = At(a);
            var end = At(b);
            var mid = At(new((a.X + b.X) / 2, (a.Y + b.Y) / 2));
            var handle = new Point3d(2 * mid.X - (start.X + end.X) / 2, 2 * mid.Y - (start.Y + end.Y) / 2,
                2 * mid.Z - (start.Z + end.Z) / 2);
            edges[i] = new(new BSplineCurve(2, [start, handle, end], knots), new(0, 1), new(i), new(next));
            uses[i] = new(new(i), false, new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0)));
        }
        return NewBody(vertices, edges, [NewLoop(uses)],
            [NewFace(surface, [new(0)])],
            [NewShell(new(0), [new(new(0), false), new(new(0), true)], [])],
            [NewRegion(true, [new(0)], true)]);

        Point3d At(Point2d uv) => surface.Evaluate(uv.X, uv.Y);
    }

    internal static Brep CreateSphericalCavity()
    {
        var outer = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(5, 5, 5)), 2);
        var merged = BrepStitcher.OrientTrimmedSurfaces([outer, sphere], unifyOnly: true).Body;
        var exteriorShells = merged.GetRegion(new(0)).Shells.ToArray().Select(merged.GetShell).ToArray();
        var outside = exteriorShells.Single(shell => shell.Faces.Length == outer.Faces.Length);
        var cavityWall = exteriorShells.Single(shell => shell.Faces.Length == sphere.Faces.Length);
        var material = merged.GetShell(merged.GetRegion(new(1)).Shells[0]);
        var voidInterior = merged.GetShell(merged.GetRegion(new(2)).Shells[0]);

        // Keep the sphere's outward face use in the surrounding material and its other use in the cavity.
        return NewBody(merged.Vertices.ToArray(), merged.Edges.ToArray(), merged.Loops.ToArray(), merged.Faces.ToArray(),
            [outside, material, NewShell(new(1), cavityWall.Faces.ToArray(), []), voidInterior],
            [NewRegion(true, [new(0)], true), NewRegion(false, [new(1), new(2)], false), NewRegion(false, [new(3)], true)]);
    }
}
