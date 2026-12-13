using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class MixedCornerSideRolesTests
{
    [Test]
    [Arguments(2, false)]
    [Arguments(5, true)]
    public async Task Should_construct_the_native_four_edge_rim_from_the_unrounded_body(int radius, bool reverseCharts)
    {
        var (body, roles) = await ReadSharpMixedCorner();
        var fixture = $"radius-{radius}";
        var (record, data) = await SolidCoreReference.ReadRecord("mixed_corner_rim_topology",
            "TEDTOOLKIT_MIXED_CORNER_RIM_TOPOLOGY_REFERENCE", $"{fixture}-open");
        var reference = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(record), validateTopology: true);
        var row = data[fixture];
        var (first, second) = ReadNotchRoundSupports(radius, radius, reverseCharts);
        var found = ExactRoundBuilder.TryCreateMixedCornerRim(body, roles, first, second, out var rim);
        await Assert.That(found).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        Point3d[] vertices = [new(row[4], row[5], row[6]), new(row[10], row[11], row[12]),
            new(row[7], row[8], row[9]), new(row[1], row[2], row[3])];
        CoonsCornerSide[] edges = [rim!.OriginalSide, rim.CrossingSection, rim.ExtendingSection, rim.ContinuedSide];
        for (var i = 0; i < edges.Length; i++)
        {
            var from = vertices[i];
            var to = vertices[(i + 1) % vertices.Length];
            var side = edges[i];
            await Assert.That(side.IsFaceSide).IsEqualTo(i is 0 or 3);
            var referenceEdge = ReadNativeRimEdge(reference, from, to);
            var curve = side.Boundary;
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            await Assert.That(curve.Evaluate(interval.Min).OffsetFrom(from).Length).IsLessThan(2e-6);
            await Assert.That(curve.Evaluate(interval.Max).OffsetFrom(to).Length).IsLessThan(2e-6);
            for (var station = 1; station < 9; station++)
            {
                var fraction = station / 9d;
                var parameter = interval.Evaluate(fraction);
                var point = curve.Evaluate(parameter);
                const double tolerance = 2e-6;
                var drop = referenceEdge.Curve.DropPoint(point, new(InitialParameter: referenceEdge.Interval.Midpoint),
                    referenceEdge.Interval).Solution;
                if (drop is not { Distance: < tolerance })
                    throw new InvalidOperationException($"Rim side {i}, station {station}: distance {drop?.Distance:G17} " +
                        $"at {point}, native site {drop?.Point}, constructed degree {curve.Degree}.");
                await Assert.That(side.Support!.Evaluate(parameter).OffsetFrom(point).Length).IsLessThan(tolerance);

                var nativePoint = referenceEdge.Curve.Evaluate(referenceEdge.Interval.Evaluate(fraction));
                var reverseDrop = curve.DropPoint(nativePoint, new(InitialParameter: interval.Midpoint), interval).Solution;
                if (reverseDrop is not { Distance: < tolerance })
                    throw new InvalidOperationException($"Native rim side {i}, station {station}: distance " +
                        $"{reverseDrop?.Distance:G17} from the constructed rim.");
            }
        }
        var wrongRail = reverseCharts ? SurfaceBoundarySides.MaximumU : SurfaceBoundarySides.MinimumV;
        await Assert.That(ExactRoundBuilder.TryCreateMixedCornerRim(body, roles, first with { CommonRail = wrongRail },
            second, out _)).IsFalse();
    }

    [Test]
    [Arguments(2, false)]
    [Arguments(2, true)]
    [Arguments(5, false)]
    [Arguments(5, true)]
    public async Task Should_trim_the_raw_notch_and_sew_its_mixed_round_patch(int radius, bool reverseCharts)
    {
        var (body, roles) = await ReadSharpMixedCorner();
        var fixture = $"radius-{radius}";
        var (record, data) = await SolidCoreReference.ReadRecord("mixed_corner_rim_topology",
            "TEDTOOLKIT_MIXED_CORNER_RIM_TOPOLOGY_REFERENCE", $"{fixture}-open");
        var native = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(record), validateTopology: true);
        var row = data[fixture];
        var (first, second) = ReadNotchRoundSupports(radius, radius, reverseCharts);
        var found = ExactRoundBuilder.TryCreateMixedCornerOpenShell(body, roles, first, second, out var opening);
        await Assert.That(found).IsTrue();

        var shell = opening!.Body;
        await Assert.That(shell.Faces.Length).IsEqualTo(native.Faces.Length);
        await Assert.That(shell.Edges.Length).IsEqualTo(native.Edges.Length);
        await Assert.That(shell.Vertices.Length).IsEqualTo(native.Vertices.Length);
        await Assert.That(shell.GetVertex(opening.Corner).Point.OffsetFrom(body.GetVertex(roles.Vertex).Point).Length)
            .IsLessThan(1e-7);
        await Assert.That(shell.IsLaminaEdge(opening.OriginalSide)).IsTrue();
        await Assert.That(shell.CheckTopology().Length).IsEqualTo(0);
        var closed = ExactRoundBuilder.TryClosePreparedMixedCorner(shell, opening.Corner, opening.OriginalSide, out var solid,
            tangencyToleranceRadians: .007);
        await Assert.That(closed).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(solid.Faces.Length).IsEqualTo((int)row[14]);
        await Assert.That(solid.Edges.Length).IsEqualTo((int)row[15]);
        await Assert.That(solid.Vertices.Length).IsEqualTo((int)row[16]);
        await Assert.That(solid.GetVolume()).IsEqualTo(row[13]).Within(.02);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(native.Faces.Length - 2);
        var serialized = BrepConverter.ToRecord(solid);
        serialized.ValidateTopology(requireMatchingTrimParameters: true);
        await VerifyRestoredCornerSeam(BrepConverter.ToKernel(serialized, validateTopology: true), row);
        var mesh = BrepTessellator.TessellateAll(serialized, new BrepTessellationOptions(.04, maximumEdgeLength: 2));
        await Assert.That(mesh.GetFacesWithTriangles(solid.Faces.Length).All(covered => covered)).IsTrue();
    }

    [Test]
    [Arguments(2, false)]
    [Arguments(5, true)]
    public async Task Should_insert_both_rounds_by_source_edge_and_match_native_closed_volume(int radius, bool exchange)
    {
        var (body, roles) = await ReadSharpMixedCorner();
        var first = new BrepEdgeRound(roles.CrossingRound, radius);
        var second = new BrepEdgeRound(roles.ExtendingRound, radius);
        if (exchange)
            (first, second) = (second, first);
        var found = ExactRoundBuilder.TryInsertMixedRound(body, first, second, out var rounded);
        await Assert.That(found).IsTrue();
        var expected = (await SolidCoreReference.ReadObservations("mixed_corner_rim_topology",
            "TEDTOOLKIT_MIXED_CORNER_RIM_TOPOLOGY_REFERENCE"))[$"radius-{radius}"];
        await Assert.That(rounded!.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.GetVolume()).IsEqualTo(expected[13]).Within(.02);
        await Assert.That(body.Faces.Length + 3).IsEqualTo(rounded.Faces.Length);
        var serialized = BrepConverter.ToRecordWithRadialUses(rounded);
        serialized.ValidateTopology(requireMatchingTrimParameters: true);
        await VerifyRestoredCornerSeam(BrepConverter.ToKernel(serialized, validateTopology: true), expected);
        await Assert.That(ExactRoundBuilder.TryInsertMixedRound(body, first with { Radius = 50 }, second, out var invalid))
            .IsFalse();
        await Assert.That(invalid).IsNull();
    }

    [Test]
    [Arguments(2)]
    [Arguments(5)]
    public async Task Should_trace_join_and_close_the_actual_native_mixed_round_rim(int radius)
    {
        var fixture = $"radius-{radius}";
        var (record, data) = await SolidCoreReference.ReadRecord("mixed_corner_rim_topology",
            "TEDTOOLKIT_MIXED_CORNER_RIM_TOPOLOGY_REFERENCE", $"{fixture}-open");
        var retained = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(record), validateTopology: true);
        var row = data[fixture];
        var originalCorner = new Point3d(row[4], row[5], row[6]);
        var railCrossing = new Point3d(row[10], row[11], row[12]);
        var corner = Enumerable.Range(0, retained.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => retained.GetVertex(id).Point.OffsetFrom(originalCorner).Length < 1e-7);
        var side = EdgeThrough(retained, corner, originalCorner.Along(railCrossing.OffsetFrom(originalCorner), .5));
        await Assert.That(row[0]).IsEqualTo(4);
        await Assert.That(Enumerable.Range(0, retained.Edges.Length)
            .Count(index => retained.IsLaminaEdge(new(index)))).IsEqualTo(4);
        await Assert.That(retained.IsManifoldSolid).IsFalse();
        var found = ExactRoundBuilder.TryClosePreparedMixedCorner(retained, corner, side,
            out var closed, modelTolerance: 2e-5, tangencyToleranceRadians: .007);
        await Assert.That(found).IsTrue();
        await Assert.That(closed!.IsManifoldSolid).IsTrue();
        await Assert.That(closed.Faces.Length).IsEqualTo((int)row[14]);
        await Assert.That(closed.Edges.Length).IsEqualTo((int)row[15]);
        await Assert.That(closed.Vertices.Length).IsEqualTo((int)row[16]);
        await Assert.That(closed.GetVolume()).IsEqualTo(row[13]).Within(.02);

        var fill = closed.GetFace(new(retained.Faces.Length));
        await Assert.That(fill.Surface.Evaluate(.5, 1).OffsetFrom(railCrossing).Length).IsLessThan(2e-5);
        var seams = closed.GetLoop(fill.Loops[0]).Edges.ToArray();
        await Assert.That(seams.Length).IsEqualTo(4);
        foreach (var seam in seams)
        {
            var edge = closed.GetEdge(seam.Edge);
            var uses = closed.GetRadialEdgeUses(seam.Edge).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            var faces = uses.Select(use => closed.GetFace(use.Face).Surface).ToArray();
            for (var i = 1; i < 32; i++)
            {
                var t = edge.Interval.Evaluate(i / 32d);
                var point = edge.Curve.Evaluate(t);
                var firstValid = closed.TryGetEdgeUseFaceFrame(uses[0], t, new(uses[0].Face, false), out var a);
                var secondValid = closed.TryGetEdgeUseFaceFrame(uses[1], t, new(uses[1].Face, false), out var b);
                await Assert.That(firstValid && secondValid).IsTrue();
                await Assert.That(faces[0].Evaluate(a.SurfaceParameters.X, a.SurfaceParameters.Y).OffsetFrom(point).Length)
                    .IsLessThan(2e-5);
                await Assert.That(faces[1].Evaluate(b.SurfaceParameters.X, b.SurfaceParameters.Y).OffsetFrom(point).Length)
                    .IsLessThan(2e-5);
                var x = a.Normal.Direction;
                var y = b.Normal.Direction;
                await Assert.That(Math.Atan2(x.Cross(y).Length, Math.Abs(x.Dot(y)))).IsLessThan(Math.PI / 180);
            }
        }
        var restored = BrepConverter.ToRecord(closed);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await VerifyRestoredCornerSeam(BrepConverter.ToKernel(restored, validateTopology: true), row);
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.04, maximumEdgeLength: 2));
        await Assert.That(mesh.GetFacesWithTriangles(closed.Faces.Length).All(covered => covered)).IsTrue();
    }

    private static async Task VerifyRestoredCornerSeam(Brep body, double[] native)
    {
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length))
            .IsEqualTo(((int)native[14], (int)native[15], (int)native[16]));
        var join = new Point3d(native[4], native[5], native[6]);
        var joint = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => body.GetVertex(id).Point.OffsetFrom(join).Length < 2e-5);
        var sides = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
            body.GetEdge(id).StartVertex == joint || body.GetEdge(id).EndVertex == joint).ToArray();
        await Assert.That(sides.Length).IsEqualTo(2);
        Point3d[] contacts = [new(native[1],native[2],native[3]), new(native[10],native[11],native[12])];
        var neighbors = new HashSet<BrepFaceId>();
        foreach (var contact in contacts)
        {
            var id = sides.Single(id =>
            {
                var candidate = body.GetEdge(id);
                var far = candidate.StartVertex == joint ? candidate.EndVertex : candidate.StartVertex;
                return body.GetVertex(far!.Value).Point.OffsetFrom(contact).Length < 2e-5;
            });
            var edge = body.GetEdge(id);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in uses)
            {
                neighbors.Add(use.Face);
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That((trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    .IsEqualTo((edge.Interval.Min, edge.Interval.Max));
                foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
                {
                    var t = edge.Interval.Evaluate(fraction);
                    var uv = trim.ParameterCurve.Evaluate(t);
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(t)).Length).IsLessThan(2e-5);
                }
            }
        }
        await Assert.That(neighbors.Count).IsEqualTo(2);
    }

    private static BSplineSurface QuarterCylinder(Point3d a, Point3d b, Point3d c, Vector3d axis) => new(1, 2,
        [a, b, c, a.Along(axis, 1), b.Along(axis, 1), c.Along(axis, 1)],
        [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1, 1, Math.Sqrt(.5), 1]);

    private static (MixedCornerRoundSupport Crossing, MixedCornerRoundSupport Extending) ReadNotchRoundSupports(
        double crossingRadius, double extendingRadius, bool reverseCharts)
    {
        // Extend the chart past each far cap to require cuts from the raw host planes.
        var crossing = QuarterCylinder(
            new(39, 20, 10 + crossingRadius), new(39, 20, 10), new(39, 20 + crossingRadius, 10), new(22, 0, 0));
        var extending = QuarterCylinder(
            new(60, 19, 10 - extendingRadius), new(60, 19, 10), new(60 - extendingRadius, 19, 10), new(0, 22, 0));
        return reverseCharts
            ? (new(crossing.SwapUV().ReverseU(), SurfaceBoundarySides.MinimumU, crossingRadius),
                new(extending.ReverseV(), SurfaceBoundarySides.MinimumV, extendingRadius))
            : (new(crossing, SurfaceBoundarySides.MaximumV, crossingRadius),
                new(extending, SurfaceBoundarySides.MaximumV, extendingRadius));
    }

    private static BrepEdge ReadNativeRimEdge(Brep body, Point3d start, Point3d end)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.StartVertex is not { } from || edge.EndVertex is not { } to || !body.IsLaminaEdge(new(i)))
                continue;
            var a = body.GetVertex(from).Point;
            var b = body.GetVertex(to).Point;
            if (Matches(a, start) && Matches(b, end) || Matches(a, end) && Matches(b, start))
                return edge;
        }
        throw new InvalidOperationException("The native reference has no matching rim edge.");

        static bool Matches(Point3d first, Point3d second) => first.OffsetFrom(second).Length < 1e-7;
    }
}
