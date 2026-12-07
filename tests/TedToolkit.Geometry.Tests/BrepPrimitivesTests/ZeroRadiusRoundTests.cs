using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class ZeroRadiusRoundTests
{
    private const double Tolerance = 1e-7;

    [Test]
    [Arguments("zero-forward", false, false)]
    [Arguments("zero-reverse", true, false)]
    [Arguments("zero-all-forward", false, true)]
    [Arguments("zero-all-reverse", true, true)]
    public async Task Should_close_the_linear_round_at_the_original_box_vertex(string name, bool zeroAtStart, bool singleEdgeApi)
    {
        var frame = Frame3d.Identity;
        if (zeroAtStart)
            await Assert.That(Frame3d.TryCreate(new(18, -4, 7), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = BrepPrimitives.CreateBox(frame, 10, 20, 30);
        var tip = frame.ToWorld(new Point3d(10, zeroAtStart ? 0 : 20, 30));
        var wide = frame.ToWorld(new Point3d(10, zeroAtStart ? 20 : 0, 30));
        var law = FindLaw(source, wide, tip, 4, 0);
        var built = singleEdgeApi
            ? ExactRoundBuilder.TryRoundEdge(source, law.Edge, law.StartRadius, law.EndRadius, out var rounded, Tolerance)
            : ExactRoundBuilder.TryRoundEdgesWithLinearRadius(source, [law], out rounded, Tolerance);
        await Assert.That(built).IsTrue();
        var body = rounded!;
        var native = await SolidCoreReference.ReadObservations("variable_edge_junctions", "TEDTOOLKIT_VARIABLE_EDGE_JUNCTIONS_SOLIDCORE_REFERENCE");
        var expected = native[name];
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(counts.SequenceEqual(expected[..4])).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        foreach (var vertex in native[$"{name}-vertices"].Chunk(3))
        {
            var point = frame.ToWorld(new Point3d(vertex[0], vertex[1], vertex[2]));
            await Close(body.Vertices.ToArray().Min(v => v.Point.OffsetFrom(point).Length), 0, Tolerance);
        }
        var face = body.Faces.ToArray().Single(face => face.SurfaceLabel is ConeFaceLabel);
        await CheckTip(body, face, tip);

        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var measured = BrepOperations.Measure(record, 1e-9);
        await Close(measured.SurfaceArea, expected[4], .001);
        await Close(measured.Volume, expected[5], 2e-5);
        await Close(6000 - measured.Volume, RemovedVolume(20, 4), 2e-5);
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var meshMeasures = HollowCylinderTests.MeasureMesh(mesh);
        var referenceMesh = native[$"{name}-mesh"];
        await Assert.That((meshMeasures.OpenEdges, meshMeasures.InvalidEdges, meshMeasures.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(referenceMesh[2..5].SequenceEqual([0d, 0d, 2d])).IsTrue();
        await Close(meshMeasures.Area, referenceMesh[5], .5);
        await Close(meshMeasures.Volume, referenceMesh[6], .8);

        var exchange = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: Tolerance)]);
        var part = StepPart21.Parse(exchange.Text);
        var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var restored = new StepGeometryReader(part, context).ReadSolid(exchange.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        var restoredRound = solid.Faces.ToArray().Single(face => face.Loops.ToArray().Any(id =>
            solid.GetLoop(id).TrimCount > solid.GetLoop(id).Edges.Length));
        await CheckTip(solid, restoredRound, tip);
        await Close(BrepOperations.Measure(restored, 1e-9).Volume, measured.Volume, 2e-5);
    }

    [Test]
    public async Task Should_use_one_vertex_for_two_zero_radius_ends()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 10);
        var tip = new Point3d(20, 20, 10);
        var alongX = FindLaw(source, new(0, 20, 10), tip, 2, 0);
        var alongY = FindLaw(source, new(20, 0, 10), tip, 2, 0);
        await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(source, [alongX, alongY], out var rounded)).IsTrue();
        var body = rounded!;
        await Assert.That((body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.IsManifoldSolid)).IsEqualTo((10, 16, 8, true));
        var faces = body.Faces.ToArray().Where(face => face.SurfaceLabel is ConeFaceLabel).ToArray();
        await Assert.That(faces.Length).IsEqualTo(2);
        var first = await CheckTip(body, faces[0], tip);
        var second = await CheckTip(body, faces[1], tip);
        await Assert.That(first).IsEqualTo(second);
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Close(4000 - BrepOperations.Measure(record, 1e-9).Volume, 2 * RemovedVolume(20, 2), 2e-5);
    }

    [Test]
    public async Task Should_trim_the_taper_when_its_neighbour_has_a_positive_radius()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 10);
        var corner = new Point3d(20, 20, 10);
        var alongX = FindLaw(source, new(0, 20, 10), corner, 2, 0);
        var alongY = FindLaw(source, new(20, 0, 10), corner, 1, 1);
        await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(source, [alongX, alongY], out var rounded)).IsTrue();
        var body = rounded!;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var cone = body.Faces.ToArray().Single(face => face.SurfaceLabel is ConeFaceLabel);
        var cylinder = body.Faces.ToArray().Single(face => face.SurfaceLabel is CylinderFaceLabel);
        var first = body.GetLoop(cone.Loops[0]);
        var second = body.GetLoop(cylinder.Loops[0]);
        await Assert.That(first.Edges.Length).IsEqualTo(first.TrimCount);
        await Assert.That(first.Edges.ToArray().Select(use => use.Edge).Intersect(second.Edges.ToArray().Select(use => use.Edge)).Count()).IsEqualTo(1);
        BrepConverter.ToRecord(body).ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = BrepTessellator.Tessellate(BrepConverter.ToRecord(body), new BrepTessellationOptions(.01));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measured.OpenEdges, measured.InvalidEdges, measured.Euler)).IsEqualTo((0, 0, 2));
    }

    [Test]
    public async Task Should_create_an_open_envelope_with_a_collapsed_end_trim()
    {
        var first = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var second = new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0));
        var tip = new Point3d(0, 0, 20);
        await Assert.That(ExactRoundBuilder.TryCreateLinearRadiusRound(new(first, 4), new(second, 4), default,
            tip, 0, out var patch)).IsTrue();
        var sheet = patch!.ToBrep();
        await Assert.That((sheet.Vertices.Length, sheet.Edges.Length, sheet.Faces.Length, sheet.IsManifoldSolid)).IsEqualTo((3, 3, 1, false));
        await CheckTip(sheet, sheet.Faces[0], tip);
        BrepConverter.ToRecord(sheet).ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static LinearRadiusEdge FindLaw(Brep body, Point3d start, Point3d end, double first, double last)
    {
        var midpoint = start.Midpoint(end);
        var id = Array.FindIndex(body.Edges.ToArray(), edge => edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(midpoint).Length < Tolerance);
        var edgeStart = body.GetVertex(body.Edges[id].StartVertex!.Value).Point;
        return edgeStart.OffsetFrom(start).Length < Tolerance ? new(new(id), first, last) : new(new(id), last, first);
    }

    private static async Task<BrepVertexId> CheckTip(Brep body, BrepFace face, Point3d tip)
    {
        var loop = body.GetLoop(face.Loops[0]);
        var collapse = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Single(trim => trim.SingularVertex.HasValue);
        var vertex = collapse.SingularVertex!.Value;
        await Close(body.GetVertex(vertex).Point.OffsetFrom(tip).Length, 0, Tolerance);
        await Assert.That(body.Vertices.ToArray().Count(v => v.Point.OffsetFrom(tip).Length < Tolerance)).IsEqualTo(1);
        await Assert.That(loop.Edges.ToArray().Count(use =>
        {
            var edge = body.GetEdge(use.Edge);
            return edge.StartVertex == vertex || edge.EndVertex == vertex;
        })).IsEqualTo(2);
        foreach (var fraction in new[] { 0d, .2, .5, .87, 1d })
        {
            var uv = collapse.ParameterCurve.Evaluate(new ParameterInterval(collapse.ParameterCurve.DomainStart,
                collapse.ParameterCurve.DomainEnd).Evaluate(fraction));
            var u = Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End);
            var v = Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End);
            await Close(face.Surface.Evaluate(u, v).OffsetFrom(tip).Length, 0, Tolerance);
        }
        return vertex;
    }

    internal static double RemovedVolume(double length, double radius)
    {
        var slope = radius / length;
        var coefficient = Math.Sqrt(2 * (1 + slope * slope));
        var section = 0d;
        // Integrate the normalized cut in sqrt(inset). Along the edge the cut
        // scales with radius squared, whose mean for a linear taper is R²/3.
        foreach (var node in GaussLegendreRule.GetNodes(32))
        {
            var sample = node.MapTo(0, 1);
            var factor = sample.Location;
            var margin = 1 - factor * factor;
            var diagonal = coefficient * factor;
            var root = 2 * margin / (diagonal + Math.Sqrt(diagonal * diagonal + 4 * margin));
            section += 2 * factor * root * root * sample.Weight;
        }
        return length * radius * radius / 3 * section;
    }

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
