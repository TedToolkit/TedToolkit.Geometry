using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal static class SweepBrepReference
{
    internal static async Task Check(Brep body, IReadOnlyDictionary<string, double[]> native, string key, bool solid,
        double? expectedVolume = null, Func<BrepFace, double[], string, Task>? checkSupport = null,
        double edgeTolerance = 1e-10, bool compareOpenEdgesByTrace = false)
    {
        await SolidBrepReference.CheckTopology(body, native, key, checkSupport ?? CheckSupport, solid,
            matchChartOrientation: false, edgeTolerance, compareOpenEdgesByTrace);
        if (solid)
        {
            var (area, volume) = await Measure(body, key);
            if (expectedVolume is { } exact)
                await GeometryAssert.Close(volume, exact, $"{key} analytic volume");
            await SolidBrepReference.CheckMass(native[key + "-mass"], area, volume, key);
        }
        else
            await Assert.That(native[key + "-mass"].SequenceEqual([0, 0])).IsTrue().Because(key);
    }

    internal static async Task CheckSupport(BrepFace face, double[] native, string key)
    {
        var surface = face.Surface;
        if (surface.IsPlanar())
        {
            var a = PlanarBrepReference.ReadPoint(native, 4);
            var b = PlanarBrepReference.ReadPoint(native, 7);
            var c = PlanarBrepReference.ReadPoint(native, 10);
            var d = PlanarBrepReference.ReadPoint(native, 13);
            Vector3d ab = new(b.X - a.X, b.Y - a.Y, b.Z - a.Z);
            Vector3d ac = new(c.X - a.X, c.Y - a.Y, c.Z - a.Z);
            Vector3d ad = new(d.X - a.X, d.Y - a.Y, d.Z - a.Z);
            var valid = Frame3d.TryCreate(a, ab, ac, out var plane) ||
                Frame3d.TryCreate(a, ab, ad, out plane) || Frame3d.TryCreate(a, ac, ad, out plane);
            await Assert.That(valid).IsTrue().Because(key);
            foreach (var point in surface.ControlPoints.ToArray())
                await GeometryAssert.Close(plane.ToLocal(point).Z, 0, $"{key} supporting plane");
            return;
        }

        (double U, double V)[] sites = [(0, 0), (1, 0), (0, 1), (1, 1), (.25, .75)];
        var (minU, maxU) = surface.DomainU;
        var (minV, maxV) = surface.DomainV;
        var best = double.PositiveInfinity;
        for (var orientation = 0; orientation < 8; orientation++)
        {
            var error = 0d;
            for (var i = 0; i < sites.Length; i++)
            {
                var (u, v) = sites[i];
                if ((orientation & 1) != 0)
                    (u, v) = (v, u);
                if ((orientation & 2) != 0)
                    u = 1 - u;
                if ((orientation & 4) != 0)
                    v = 1 - v;
                var point = surface.Evaluate(double.Lerp(minU, maxU, u), double.Lerp(minV, maxV, v));
                var expected = PlanarBrepReference.ReadPoint(native, 4 + 3 * i);
                error = Math.Max(error, double.Hypot(double.Hypot(point.X - expected.X, point.Y - expected.Y), point.Z - expected.Z));
            }
            best = Math.Min(best, error);
        }
        await Assert.That(best).IsLessThanOrEqualTo(1e-10).Because($"{key} normalized supporting surface");
    }

    internal static async Task<(double Area, double Volume)> Measure(Brep body, string key)
    {
        var area = 0d;
        var volume = 0d;
        var voidShells = body.Regions.ToArray().Where(region => region.IsVoid).SelectMany(region => region.Shells.ToArray());
        foreach (var shellId in voidShells)
            foreach (var side in body.GetShell(shellId).Faces.ToArray())
            {
                var surface = body.GetFace(side.Face).Surface;
                if (!surface.IsPlanar())
                {
                    var wall = SolidBrepReference.IntegrateSupport(surface, Frame3d.Identity);
                    area += wall.Area;
                    volume += side.IsReversed ? -wall.Volume : wall.Volume;
                    continue;
                }
                var (u, v) = (surface.DomainU, surface.DomainV);
                var (point, du, dv) = surface.EvaluateWithDerivatives(double.Lerp(u.Start, u.End, .5), double.Lerp(v.Start, v.End, .5));
                var valid = Frame3d.TryCreate(default, du, dv, out var frame);
                await Assert.That(valid).IsTrue().Because(key);
                var cap = SolidBrepReference.MeasureBoundary(body, side, frame);
                area += Math.Abs(cap.Area);
                volume += cap.Area * frame.ToLocal(point).Z / 3;
            }
        return (area, volume);
    }

    internal static BSplineCurve Line(Point3d first, Point3d last) => new LineSegment3d(first, last).ToBSplineCurve();

    internal static async Task CheckDetached(Brep body, IReadOnlyDictionary<string, double[]> native, string key, int sourceEdges)
    {
        await Assert.That(native[key + "-status"].Single()).IsEqualTo(1000d);
        var counts = native[key + "-counts"];
        await Assert.That(body.Vertices.Length).IsEqualTo((int)counts[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)counts[1]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)counts[2]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)counts[3]);
        await Assert.That(body.Regions.Length).IsEqualTo((int)counts[4]);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(counts[5] == 1);

        // Independent sheets can have distinct vertices and edges at coincident positions.
        var vertices = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        var nativeVertices = native[key + "-vertices"];
        for (var i = 0; i < (int)nativeVertices[0]; i++)
        {
            var point = PlanarBrepReference.ReadPoint(nativeVertices, 1 + 3 * i);
            var match = vertices.FindIndex(candidate => Near(candidate, point));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"detached vertex {i}");
            vertices.RemoveAt(match);
        }
        await Assert.That(vertices.Count).IsEqualTo(0);

        var edges = body.Edges.ToArray().Select((edge, index) => (Edge: edge, Id: new BrepEdgeId(index))).ToList();
        var nativeEdges = native[key + "-edges"];
        var mappedEdges = new BrepEdgeId[(int)counts[1]];
        for (var i = 0; i < (int)counts[1]; i++)
        {
            var samples = Enumerable.Range(0, 5).Select(j => PlanarBrepReference.ReadPoint(nativeEdges, i * 17 + 2 + 3 * j))
                .ToArray();
            var match = edges.FindIndex(edge => Matches(edge.Edge, samples, false) || Matches(edge.Edge, samples, true));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"detached edge {i}");
            mappedEdges[i] = edges[match].Id;
            edges.RemoveAt(match);
        }
        await Assert.That(edges.Count).IsEqualTo(0);

        var wireGroups = new List<BrepEdgeId[]>();
        var wires = native[key + "-wires"];
        for (var i = 0; i < wires.Length;)
        {
            var count = (int)wires[i++];
            if (count > 0)
                wireGroups.Add(wires.Skip(i).Take(count).Select(index => mappedEdges[(int)index]).ToArray());
            i += count;
        }
        var wireShells = body.Shells.ToArray().Where(shell => !shell.WireEdges.IsEmpty).ToArray();
        await Assert.That(wireShells.Length).IsEqualTo(wireGroups.Count);
        foreach (var shell in wireShells)
        {
            await Assert.That(body.GetRegion(shell.Region).IsExterior).IsTrue();
            await Assert.That(shell.Faces.Length).IsEqualTo(0);
            var group = shell.WireEdges.ToArray().ToHashSet();
            var match = wireGroups.FindIndex(ids => group.SetEquals(ids));
            await Assert.That(match).IsGreaterThanOrEqualTo(0);
            wireGroups.RemoveAt(match);
        }

        var sheets = body.Shells.ToArray().Where(shell => shell.Faces.Length == 2).ToArray();
        await Assert.That(sheets.Length).IsEqualTo((int)counts[3] - 2 - wireShells.Length);
        var sheetEdges = new HashSet<BrepEdgeId>();
        foreach (var shell in sheets)
        {
            await Assert.That(body.GetRegion(shell.Region).IsExterior).IsTrue();
            var front = shell.Faces[0];
            var back = shell.Faces[1];
            await Assert.That(front.Face).IsEqualTo(back.Face);
            await Assert.That(front.IsReversed).IsEqualTo(!back.IsReversed);
            await Assert.That(shell.WireEdges.Length).IsEqualTo(0);
            foreach (var id in body.GetFace(front.Face).Loops.ToArray())
            {
                var uses = body.GetLoop(id).Edges.ToArray();
                foreach (var use in uses)
                {
                    await Assert.That(use.Edge.Index).IsGreaterThanOrEqualTo(sourceEdges);
                    await Assert.That(sheetEdges.Add(use.Edge)).IsTrue();
                }
                await PlanarBrepReference.CheckLoopGeometry(body, front, uses, key, hole: id != body.GetFace(front.Face).Loops[0]);
            }
        }

        static bool Near(Point3d a, Point3d b) => SurfacePointReference.Separation(a, b) <= 1e-10;

        static bool Matches(BrepEdge edge, Point3d[] samples, bool reversed) =>
            Enumerable.Range(0, samples.Length).All(i => Near(samples[i],
                edge.Curve.Evaluate(edge.Interval.Evaluate((reversed ? samples.Length - 1 - i : i) / (samples.Length - 1d)))));
    }
}
