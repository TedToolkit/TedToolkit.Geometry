namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal static class SolidBrepReference
{
    public static async Task CheckCoincidentGeometry(Brep body, IReadOnlyDictionary<string, double[]> native, string key)
    {
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length,
            body.Shells.Length, body.Regions.Length, body.IsManifoldSolid ? 1 : 0];
        await Assert.That(counts.SequenceEqual(native[key + "-counts"])).IsTrue().Because($"{key} topology counts");

        var vertices = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        var nativeVertices = native[key + "-vertices"];
        for (var i = 0; i < counts[0]; i++)
        {
            var point = PlanarBrepReference.ReadPoint(nativeVertices, 1 + 3 * i);
            var match = vertices.FindIndex(candidate => Coincident(candidate, point));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"{key} vertex multiplicity");
            vertices.RemoveAt(match);
        }

        var edges = body.Edges.ToArray().ToList();
        var nativeEdges = native[key + "-edges"];
        for (var i = 0; i < counts[1]; i++)
        {
            var samples = Enumerable.Range(0, 5)
                .Select(sample => PlanarBrepReference.ReadPoint(nativeEdges, i * 17 + 2 + sample * 3)).ToArray();
            var match = edges.FindIndex(edge => Matches(edge, samples, false) || Matches(edge, samples, true));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"{key} spatial edge multiplicity");
            edges.RemoveAt(match);
        }

        var values = native[key + "-shells"];
        var signatures = new List<(bool Exterior, int Uses)>();
        for (var offset = 0; offset < values.Length;)
        {
            var exterior = native[key + "-regions"][(int)values[offset++]] == 1;
            var faces = (int)values[offset++];
            signatures.Add((exterior, faces));
            for (var i = 0; i < faces; i++)
            {
                offset += 2;
                var loops = (int)values[offset++];
                for (var j = 0; j < loops; j++)
                {
                    var uses = (int)values[offset++];
                    offset += uses * 3;
                }
            }
        }
        await Assert.That(body.Shells.ToArray().Select(shell => (body.GetRegion(shell.Region).IsExterior, shell.Faces.Length))
            .Order().SequenceEqual(signatures.Order())).IsTrue().Because($"{key} shell membership sizes");

        static bool Matches(BrepEdge edge, Point3d[] points, bool reversed) => Enumerable.Range(0, 5).All(i =>
            Coincident(edge.Curve.Evaluate(edge.Interval.Evaluate((reversed ? 4 - i : i) / 4d)), points[i]));
    }

    private static bool Coincident(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z) <= 1e-10;

    internal static async Task Check(Brep body, IReadOnlyDictionary<string, double[]> native, string key,
        Frame3d frame, double height, double capArea, double perimeter, bool hasAnnularCaps = false)
    {
        await CheckTopology(body, native, key, (face, samples, label) => hasAnnularCaps && face.Loops.Length == 2
            ? CheckCapPlane(face.Surface, samples, frame, height, label)
            : PlanarBrepReference.CheckSurface(face.Surface, samples, label));

        var (actualArea, actualPerimeter) = TopMeasurements(body, frame, height);
        await GeometryAssert.Close(actualArea, capArea, $"{key} cap area");
        await GeometryAssert.Close(actualPerimeter, perimeter, $"{key} cap perimeter");
        await CheckMass(native[key + "-mass"], 2 * actualArea + actualPerimeter * height, actualArea * height, key);
    }

    internal static async Task CheckTopology(Brep body, IReadOnlyDictionary<string, double[]> native, string key,
        Func<BrepFace, double[], string, Task> checkSupport, bool manifold = true, bool matchChartOrientation = true,
        double edgeTolerance = 1e-10, bool compareOpenEdgesByTrace = false, double trimTolerance = 1e-10, int trimSamples = 8)
    {
        var counts = native[key + "-counts"];
        await Assert.That(body.Vertices.Length).IsEqualTo((int)counts[0]).Because(key);
        await Assert.That(body.Edges.Length).IsEqualTo((int)counts[1]).Because(key);
        await Assert.That(body.Faces.Length).IsEqualTo((int)counts[2]).Because(key);
        await Assert.That(body.Shells.Length).IsEqualTo((int)counts[3]).Because(key);
        await Assert.That(body.Regions.Length).IsEqualTo((int)counts[4]).Because(key);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(counts[5] == 1).Because(key);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(manifold).Because(key);

        var regions = native[key + "-regions"];
        var shells = native[key + "-shells"];
        var edges = await PlanarBrepReference.MatchEdges(body, native[key + "-vertices"], native[key + "-edges"], key,
            edgeTolerance, compareOpenEdgesByTrace);
        var faceMap = new Dictionary<int, BrepFaceId>();
        var regionMap = new Dictionary<int, BrepRegionId>();
        var usedShells = new HashSet<int>();
        var offset = 0;
        for (var i = 0; i < body.Shells.Length; i++)
        {
            var nativeRegion = (int)shells[offset++];
            var exterior = regions[nativeRegion] == 1;
            var faceCount = (int)shells[offset++];
            var nativeFaces = new NativeFaceUse[faceCount];
            for (var j = 0; j < faceCount; j++)
            {
                var nativeId = (int)shells[offset++];
                var reversed = shells[offset++] < 0;
                var loops = new (BrepEdgeId Id, bool Reversed)[(int)shells[offset++]][];
                for (var k = 0; k < loops.Length; k++)
                {
                    var uses = new (BrepEdgeId Id, bool Reversed)[(int)shells[offset++]];
                    for (var m = 0; m < uses.Length; m++)
                    {
                        var mapped = edges[(int)shells[offset++]];
                        uses[m] = (mapped.Id, mapped.Reversed ^ (shells[offset++] < 0));
                        offset++; // The native trim may be absent. Managed trim correspondence is asserted for every use.
                    }
                    loops[k] = uses;
                }

                nativeFaces[j] = new(nativeId, reversed, loops);
            }
            var candidates = Enumerable.Range(0, body.Shells.Length).Where(index =>
            {
                var shell = body.GetShell(new(index));
                return !usedShells.Contains(index) && shell.Faces.Length == faceCount &&
                    body.GetRegion(shell.Region).IsExterior == exterior &&
                    nativeFaces.All(nativeFace => shell.Faces.ToArray().Any(side => Matches(body, side, nativeFace, matchChartOrientation)));
            }).ToArray();
            await Assert.That(candidates.Length).IsEqualTo(1).Because($"{key} shell {i} and oriented incidence");
            var managedShell = candidates[0];
            usedShells.Add(managedShell);
            var matchShell = body.GetShell(new(managedShell));
            await Assert.That(body.GetRegion(matchShell.Region).Shells.ToArray()).Contains(new BrepShellId(managedShell)).Because(key);
            if (!regionMap.TryAdd(nativeRegion, matchShell.Region))
                await Assert.That(matchShell.Region).IsEqualTo(regionMap[nativeRegion]).Because(key);
            var usedFaces = new HashSet<BrepFaceUse>();
            foreach (var nativeFace in nativeFaces)
            {
                var matches = matchShell.Faces.ToArray()
                    .Where(side => Matches(body, side, nativeFace, matchChartOrientation)).ToArray();
                await Assert.That(matches.Length).IsEqualTo(1).Because($"{key} native face {nativeFace.Id} and loop incidence");
                var match = matches[0];
                await Assert.That(usedFaces.Add(match)).IsTrue().Because(key);
                if (!faceMap.TryAdd(nativeFace.Id, match.Face))
                    await Assert.That(match.Face).IsEqualTo(faceMap[nativeFace.Id]).Because($"{key} shared face");
                var face = body.GetFace(match.Face);
                for (var k = 0; k < nativeFace.Loops.Length; k++)
                    await PlanarBrepReference.CheckLoop(body, match, face.Loops[k], nativeFace.Loops[k], key, hole: k > 0, trimTolerance, trimSamples);
            }
        }
        await Assert.That(offset).IsEqualTo(shells.Length).Because(key);
        await Assert.That(regionMap.Values.Distinct().Count()).IsEqualTo(body.Regions.Length).Because(key);
        await Assert.That(faceMap.Values.Distinct().Count()).IsEqualTo(body.Faces.Length).Because(key);
        foreach (var (nativeId, managedId) in faceMap)
        {
            var face = body.GetFace(managedId);
            var surface = native[$"{key}-face-{nativeId}-surface"];
            await checkSupport(face, surface, $"{key} face {nativeId}");
        }
    }

    internal static async Task CheckMass(double[] mass, double area, double volume, string key)
    {
        await Assert.That(Math.Abs(area / mass[0] - 1))
            .IsLessThanOrEqualTo(1e-4).Because($"{key} native surface area");
        await Assert.That(Math.Abs(volume / mass[1] - 1))
            .IsLessThanOrEqualTo(1e-4).Because($"{key} native volume");
    }

    private static bool Matches(Brep body, BrepFaceUse side, NativeFaceUse native, bool matchChartOrientation)
    {
        var face = body.GetFace(side.Face);
        if (matchChartOrientation && side.IsReversed != native.Reversed || face.Loops.Length != native.Loops.Length)
            return false;
        for (var i = 0; i < native.Loops.Length; i++)
        {
            var loop = face.Loops[i];
            var count = body.GetLoop(loop).Edges.Length;
            var expected = native.Loops[i];
            if (expected.Length != count)
                return false;
            var actual = Enumerable.Range(0, count).Select(j => body.GetLoopEdgeUse(side, loop, j))
                .Select(use => (use.Edge, use.IsReversed)).ToArray();
            if (!Enumerable.Range(0, count).Any(start =>
                Enumerable.Range(0, count).All(j => actual[(j + start) % count] == expected[j])))
                return false;
        }
        return true;
    }

    private sealed record NativeFaceUse(int Id, bool Reversed, (BrepEdgeId Id, bool Reversed)[][] Loops);

    internal static async Task CheckCapPlane(BSplineSurface surface, double[] native, Frame3d frame, double height, string key)
    {
        var first = frame.ToLocal(PlanarBrepReference.ReadPoint(native, 4));
        var alongU = frame.ToLocal(PlanarBrepReference.ReadPoint(native, 7));
        var alongV = frame.ToLocal(PlanarBrepReference.ReadPoint(native, 10));
        var nativeWinding = (alongU.X - first.X) * (alongV.Y - first.Y) - (alongU.Y - first.Y) * (alongV.X - first.X);
        var expectedHeight = nativeWinding > 0 ? height : 0;
        var u = surface.DomainU;
        var v = surface.DomainV;
        for (var i = 0; i < 5; i++)
            await GeometryAssert.Close(frame.ToLocal(PlanarBrepReference.ReadPoint(native, 4 + i * 3)).Z, expectedHeight, key);
        foreach (var (s, t) in new[] { (0d, 0d), (1d, 0d), (0d, 1d), (1d, 1d), (.25, .75) })
            await GeometryAssert.Close(frame.ToLocal(surface.Evaluate(double.Lerp(u.Start, u.End, s), double.Lerp(v.Start, v.End, t))).Z,
                expectedHeight, key);
        var jet = surface.EvaluateJet(double.Lerp(u.Start, u.End, .5), double.Lerp(v.Start, v.End, .5));
        var du = frame.ToLocal(jet.DerivativeU);
        var dv = frame.ToLocal(jet.DerivativeV);
        await Assert.That(Math.Sign(du.X * dv.Y - du.Y * dv.X)).IsEqualTo(Math.Sign(nativeWinding)).Because($"{key} cap normal");
    }

    internal static (double Area, double Perimeter) TopMeasurements(Brep body, Frame3d frame, double height)
    {
        var exterior = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region).IsExterior);
        var top = exterior.Faces.ToArray().Single(side =>
            body.GetFace(side.Face).Surface.ControlPoints.ToArray().All(point => Math.Abs(frame.ToLocal(point).Z - height) < 1e-10));
        return MeasureBoundary(body, top, frame);
    }

    internal static (double Area, double Perimeter) MeasureBoundary(Brep body, BrepFaceUse side, Frame3d frame)
    {
        var area = 0d;
        var perimeter = 0d;
        foreach (var loop in body.GetFace(side.Face).Loops)
            for (var i = 0; i < body.GetLoop(loop).Edges.Length; i++)
            {
                var use = body.GetLoopEdgeUse(side, loop, i);
                var edge = body.GetEdge(use.Edge);
                var knots = edge.Curve is BSplineCurve spline ? spline.Knots.ToArray() : [edge.Interval.Min, edge.Interval.Max];
                for (var j = 1; j < knots.Length; j++)
                {
                    var start = Math.Max(edge.Interval.Min, knots[j - 1]);
                    var end = Math.Min(edge.Interval.Max, knots[j]);
                    if (end <= start)
                        continue;
                    foreach (var node in GaussLegendreRule.GetNodes(16))
                    {
                        var mapped = node.MapTo(start, end);
                        var jet = edge.Curve.EvaluateJet(mapped.Location, SplineKnotSide.Right);
                        var point = frame.ToLocal(jet.Position);
                        var tangent = frame.ToLocal(jet.FirstDerivative);
                        area += (use.IsReversed ? -.5 : .5) * mapped.Weight * (point.X * tangent.Y - point.Y * tangent.X);
                        perimeter += mapped.Weight * double.Hypot(tangent.X, tangent.Y);
                    }
                }
            }
        return (area, perimeter);
    }

    internal static (double Area, double Volume) IntegrateSupport(BSplineSurface surface, Frame3d frame)
    {
        var u = surface.KnotsU.ToArray().Distinct().ToArray();
        var v = surface.KnotsV.ToArray().Distinct().ToArray();
        var nodes = GaussLegendreRule.GetNodes(14);
        var area = 0d;
        var volume = 0d;
        for (var i = 1; i < u.Length; i++)
            for (var j = 1; j < v.Length; j++)
                foreach (var uNode in nodes)
                    foreach (var vNode in nodes)
                    {
                        var s = uNode.MapTo(u[i - 1], u[i]);
                        var t = vNode.MapTo(v[j - 1], v[j]);
                        var (point, du, dv) = surface.EvaluateWithDerivatives(s.Location, t.Location);
                        var local = frame.ToLocal(point);
                        var a = frame.ToLocal(du);
                        var b = frame.ToLocal(dv);
                        var nx = a.Y * b.Z - a.Z * b.Y;
                        var ny = a.Z * b.X - a.X * b.Z;
                        var nz = a.X * b.Y - a.Y * b.X;
                        var weight = s.Weight * t.Weight;
                        area += weight * double.Hypot(double.Hypot(nx, ny), nz);
                        volume += weight * (local.X * nx + local.Y * ny + local.Z * nz) / 3;
                    }
        return (area, volume);
    }
}
