using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal static class PlanarBrepReference
{
    internal static Frame3d Translated => Frame3d.Identity.Translate(new(4, -3, 7));

    internal static Frame3d Rotated => Frame3d.TryCreate(new(3, -4, 5), new(0, 1, 0), new(0, 0, 1), out var frame)
        ? frame : throw new InvalidDataException("Invalid rotated primitive fixture.");

    internal static Frame3d Oblique => Frame3d.TryCreate(new(-1, 4, 2), new(1, 1, 0), new(-1, 1, 2), out var frame)
        ? frame : throw new InvalidDataException("Invalid oblique primitive fixture.");

    internal static async Task CheckBody(Brep body, IReadOnlyDictionary<string, double[]> observations, string key)
    {
        var counts = observations[key + "-counts"];
        await Assert.That(body.Vertices.Length).IsEqualTo((int)counts[0]).Because(key);
        await Assert.That(body.Edges.Length).IsEqualTo((int)counts[1]).Because(key);
        await Assert.That(body.Faces.Length).IsEqualTo((int)counts[2]).Because(key);
        await Assert.That(body.Shells.Length).IsEqualTo((int)counts[3]).Because(key);
        await Assert.That(body.Regions.Length).IsEqualTo((int)counts[4]).Because(key);
        await Assert.That(counts[5]).IsEqualTo(0d).Because("The native planar primitive is a sheet");
        await Assert.That(body.IsManifoldSolid).IsFalse().Because(key);
        await Assert.That(body.Loops.Length).IsEqualTo(1).Because(key);
        await Assert.That(observations[key + "-rectangular-trim"].Single()).IsEqualTo(1d).Because("The native flag is set for both planar fixtures");

        for (var i = 0; i < body.Regions.Length; i++)
            await Assert.That(body.GetRegion(new(i)).IsExterior).IsEqualTo(observations[key + "-regions"][i] == 1).Because(key);

        var edges = await MatchEdges(body, observations[key + "-vertices"], observations[key + "-edges"], key);
        for (var i = 0; i < body.Faces.Length; i++)
            await CheckSurface(body.GetFace(new(i)).Surface, observations[$"{key}-face-{i}-surface"], key);
        await CheckShells(body, observations[key + "-shells"], edges, key);
    }

    internal static async Task<(BrepEdgeId Id, bool Reversed)[]> MatchEdges(Brep body, double[] vertexData,
        double[] edgeData, string key, double edgeTolerance = 1e-10, bool compareOpenEdgesByTrace = false)
    {
        var vertices = new BrepVertexId[(int)vertexData[0]];
        for (var i = 0; i < vertices.Length; i++)
        {
            var expected = ReadPoint(vertexData, 1 + 3 * i);
            var matches = Enumerable.Range(0, body.Vertices.Length).Where(index => Near(body.GetVertex(new(index)).Point, expected)).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1).Because($"{key} vertex {i}");
            vertices[i] = new(matches[0]);
        }
        await Assert.That(vertices.Distinct().Count()).IsEqualTo(body.Vertices.Length).Because(key);

        const int edgeStride = 2 + 5 * 3;
        await Assert.That(edgeData.Length).IsEqualTo(edgeStride * body.Edges.Length).Because(key);
        var edges = new (BrepEdgeId Id, bool Reversed)[body.Edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var offset = i * edgeStride;
            var start = ReadEndpoint(edgeData[offset], vertices);
            var end = ReadEndpoint(edgeData[offset + 1], vertices);
            var samples = Enumerable.Range(0, 5).Select(j => ReadPoint(edgeData, offset + 2 + 3 * j)).ToArray();
            var matches = new List<(BrepEdgeId Id, bool Reversed)>();
            for (var j = 0; j < body.Edges.Length; j++)
            {
                var id = new BrepEdgeId(j);
                var edge = body.GetEdge(id);
                var compareTrace = compareOpenEdgesByTrace && start != end;
                if (edge.StartVertex == start && edge.EndVertex == end && Matches(edge, samples, reversed: false, edgeTolerance, compareTrace))
                    matches.Add((id, false));
                if (edge.StartVertex == end && edge.EndVertex == start && Matches(edge, samples, reversed: true, edgeTolerance, compareTrace))
                    matches.Add((id, true));
            }
            await Assert.That(matches.Count).IsEqualTo(1).Because($"{key} edge {i} geometry and incidence");
            edges[i] = matches[0];
        }
        await Assert.That(edges.Select(edge => edge.Id).Distinct().Count()).IsEqualTo(body.Edges.Length).Because(key);

        return edges;
    }

    internal static async Task CheckSurface(BSplineSurface surface, double[] native, string key)
    {
        await GeometryAssert.Close(surface.DomainU.Start, native[0], key);
        await GeometryAssert.Close(surface.DomainV.Start, native[1], key);
        await GeometryAssert.Close(surface.DomainU.End, native[2], key);
        await GeometryAssert.Close(surface.DomainV.End, native[3], key);
        Point2d[] samples = [new(0, 0), new(1, 0), new(0, 1), new(1, 1), new(.25, .75)];
        for (var i = 0; i < samples.Length; i++)
        {
            var u = double.Lerp(surface.DomainU.Start, surface.DomainU.End, samples[i].X);
            var v = double.Lerp(surface.DomainV.Start, surface.DomainV.End, samples[i].Y);
            await CheckPoint(surface.Evaluate(u, v), ReadPoint(native, 4 + i * 3), $"{key} support sample {i}");
        }
    }

    private static async Task CheckShells(Brep body, double[] native,
        (BrepEdgeId Id, bool Reversed)[] edges, string key)
    {
        var offset = 0;
        for (var i = 0; i < body.Shells.Length; i++)
        {
            var shell = body.GetShell(new(i));
            await Assert.That(shell.Region.Index).IsEqualTo((int)native[offset++]).Because(key);
            await Assert.That(body.GetRegion(shell.Region).Shells.ToArray()).Contains(new BrepShellId(i)).Because(key);
            var faceCount = (int)native[offset++];
            await Assert.That(shell.Faces.Length).IsEqualTo(faceCount).Because(key);
            for (var j = 0; j < faceCount; j++)
            {
                var face = new BrepFaceId((int)native[offset++]);
                var side = new BrepFaceUse(face, native[offset++] < 0);
                await Assert.That(shell.Faces.ToArray()).Contains(side).Because(key);
                var loops = body.GetFace(side.Face).Loops.ToArray();
                var loopCount = (int)native[offset++];
                await Assert.That(loops.Length).IsEqualTo(loopCount).Because(key);
                for (var k = 0; k < loopCount; k++)
                {
                    var useCount = (int)native[offset++];
                    var expected = new (BrepEdgeId Id, bool Reversed)[useCount];
                    for (var m = 0; m < useCount; m++)
                    {
                        var nativeEdge = edges[(int)native[offset++]];
                        expected[m] = (nativeEdge.Id, nativeEdge.Reversed ^ (native[offset++] < 0));
                        await Assert.That(native[offset++]).IsEqualTo(0d).Because("The native primitive has no stored trim curve");
                    }
                    await CheckLoop(body, side, loops[k], expected, key);
                }
            }
        }
        await Assert.That(offset).IsEqualTo(native.Length).Because(key);
    }

    internal static async Task CheckLoop(Brep body, BrepFaceUse faceUse, BrepLoopId loop,
        (BrepEdgeId Id, bool Reversed)[] native, string key, bool hole = false, double trimTolerance = 1e-10, int trimSamples = 8)
    {
        var uses = Enumerable.Range(0, body.GetLoop(loop).Edges.Length).Select(i => body.GetLoopEdgeUse(faceUse, loop, i)).ToArray();
        await Assert.That(uses.Length).IsEqualTo(native.Length).Because(key);
        var managed = uses.Select(use => (use.Edge, use.IsReversed)).ToArray();
        var matches = Enumerable.Range(0, native.Length).Any(start =>
            native.Select((edge, i) => edge == managed[(i + start) % managed.Length]).All(equal => equal));
        await Assert.That(matches).IsTrue().Because($"{key} cyclic edge order and orientation");
        await CheckLoopGeometry(body, faceUse, uses, key, hole, trimTolerance, trimSamples);
    }

    internal static async Task CheckLoopGeometry(Brep body, BrepFaceUse faceUse, BrepEdgeUse[] uses, string key, bool hole,
        double trimTolerance = 1e-10, int trimSamples = 8)
    {
        var surface = body.GetFace(faceUse.Face).Surface;
        var polygon = new List<Point2d>();
        for (var i = 0; i < uses.Length; i++)
        {
            var current = uses[i];
            var next = uses[(i + 1) % uses.Length];
            var edge = body.GetEdge(current.Edge);
            var following = body.GetEdge(next.Edge);
            await Assert.That(current.IsReversed ? edge.StartVertex : edge.EndVertex)
                .IsEqualTo(next.IsReversed ? following.EndVertex : following.StartVertex).Because($"{key} topological closure");
            for (var j = 0; j <= trimSamples; j++)
            {
                var fraction = j / (double)trimSamples;
                var uv = body.EvaluateParameterCurve(current, fraction);
                var point = body.EvaluateEdgeUse(current, fraction);
                await Assert.That(SurfacePointReference.Separation(surface.Evaluate(uv.X, uv.Y), point))
                    .IsLessThanOrEqualTo(trimTolerance)
                    .Because($"{key} face {faceUse.Face.Index}, edge {current.Edge.Index}, fraction {fraction} trim and spatial correspondence");
                if (j < trimSamples)
                    polygon.Add(uv);
            }
            await Assert.That(SurfacePointReference.Separation(body.EvaluateEdgeUse(current, 1), body.EvaluateEdgeUse(next, 0)))
                .IsLessThanOrEqualTo(trimTolerance).Because($"{key} geometric closure");
        }

        var twiceArea = 0d;
        for (var i = 0; i < polygon.Count; i++)
        {
            var a = polygon[i];
            var b = polygon[(i + 1) % polygon.Count];
            twiceArea += a.X * b.Y - a.Y * b.X;
        }
        if (hole && uses.Length == 2 && uses[0].Edge == uses[1].Edge && uses[0].IsReversed != uses[1].IsReversed)
            await Assert.That(Math.Abs(twiceArea)).IsLessThanOrEqualTo(1e-12).Because($"{key} zero area of the interior cut");
        else
            await Assert.That(Math.Sign(twiceArea)).IsEqualTo(faceUse.IsReversed ^ hole ? -1 : 1).Because($"{key} winding of the face side");
    }

    private static bool Matches(BrepEdge edge, Point3d[] samples, bool reversed, double tolerance, bool compareTrace)
    {
        for (var i = 0; i < samples.Length; i++)
        {
            var parameter = edge.Interval.Evaluate(reversed ? 1 - i / 4d : i / 4d);
            if (SurfacePointReference.Separation(edge.Curve.Evaluate(parameter), samples[i]) <= tolerance)
                continue;
            if (!compareTrace || edge.Curve.DropPoint(samples[i], new(InitialParameter: parameter), edge.Interval).Solution is not { } drop ||
                drop.Distance > tolerance)
                return false;
        }
        return true;
    }

    private static BrepVertexId? ReadEndpoint(double index, BrepVertexId[] vertices) => index < 0 ? null : vertices[(int)index];

    internal static Point3d ReadPoint(double[] values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);

    private static bool Near(Point3d first, Point3d second) => SurfacePointReference.Separation(first, second) <= 1e-10;

    internal static async Task CheckPoint(Point3d first, Point3d second, string key) =>
        await Assert.That(SurfacePointReference.Separation(first, second)).IsLessThanOrEqualTo(1e-10).Because(key);
}
