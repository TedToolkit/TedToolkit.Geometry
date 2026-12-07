using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSingularFaceWriterTests
{
    private static readonly Frame3d Frame = Frame3d.FromEulerAngles(0, 0, 0, new(3, 4, 5));

    [Test]
    [Arguments("sphere")]
    [Arguments("cone")]
    [Arguments("spline-pole")]
    [Arguments("horn-sector")]
    public async Task Should_write_collapsed_trims_as_shared_vertices_on_the_spatial_boundary(string key)
    {
        var (source, supportType, area, volume) = Source(key);
        var faceIndex = Enumerable.Range(0, source.Faces.Length).Single(index => HasSingularTrim(source, source.Faces[index]));
        var (items, exchange) = Write(source);
        var reader = new StepGeometryReader(exchange);
        var face = exchange.Entities[items.Faces[faceIndex]];
        var supportId = Referenced(face.Parameters[2]);
        await Assert.That(reader.ReadSurface(supportId).GetType()).IsEqualTo(supportType);
        var uses = 0;
        foreach (var boundId in References(face.Parameters[1]))
        {
            var loop = exchange.Entities[Referenced(exchange.Entities[boundId].Parameters[1])];
            if (loop.Name != "EDGE_LOOP")
                continue;
            var traversal = References(loop.Parameters[1]).Select(reader.ReadEdgeUse).ToArray();
            uses += traversal.Length;
            for (var i = 0; i < traversal.Length; i++)
                await Assert.That(traversal[i].End.Id).IsEqualTo(traversal[(i + 1) % traversal.Length].Start.Id);
        }
        var native = (await SolidCoreReference.ReadObservations("step_singular_faces", "TEDTOOLKIT_STEP_SINGULAR_FACES_SOLIDCORE_REFERENCE"))[key];
        var pcurves = exchange.Entities.Values.Count(entity => entity.Name == "PCURVE" && Referenced(entity.Parameters[1]) == supportId);
        var observed = new double[] { items.Solids.Length, Count("ADVANCED_FACE"), Count("VERTEX_POINT"), Count("EDGE_CURVE"),
            Count("VERTEX_LOOP"), uses, pcurves, face.Parameters[3].AsBoolean() == true ? 1 : 0 };
        string[] properties = ["solids", "faces", "vertices", "edges", "point bounds", "edge uses", "bound pcurves", "same_sense"];
        for (var i = 0; i < observed.Length; i++)
        {
            var expected = i == 6 && key is "sphere" or "cone" ? uses : native[i];
            await Assert.That(observed[i]).IsEqualTo(expected).Because($"{key} {properties[i]}");
        }
        var restored = reader.ReadSolid(items.Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var oldPoles = PolePoints(source);
        var newPoles = PolePoints(restored);
        await Assert.That(newPoles.Length).IsEqualTo(oldPoles.Length);
        foreach (var expected in oldPoles)
            await Assert.That(newPoles.Any(point => point.OffsetFrom(expected).Length <= 1e-7)).IsTrue();
        var measured = BrepOperations.Measure(restored, 1e-8);
        await Assert.That(measured.SolidCount).IsEqualTo(1);
        await Near(measured.SurfaceArea, area);
        await Near(measured.Volume, volume);
        var original = BrepOperations.Measure(source, 1e-8);
        await Near(original.SurfaceArea, native[8]);
        await Near(original.Volume, native[9]);
        await Near(measured.SurfaceArea, native[10]);
        await Near(measured.Volume, native[11]);

        int Count(string name) => exchange.Entities.Values.Count(entity => entity.Name == name);
    }

    [Test]
    public async Task Should_convert_an_inner_collapsed_bound_to_a_vertex_loop()
    {
        var planar = Fixture().ReadPlanarFace(74);
        var face = planar.Faces.Single();
        var loopIndex = face.Loops[1];
        var vertex = planar.Loops[loopIndex].Vertex!.Value;
        var point = CoordinateConversion.Read(planar.Vertices[vertex].Point);
        var plane = SurfaceConverter.ToKernel(face.Plane!);
        await Assert.That(new SurfaceProjector(plane).TryProject(point, out var projected)).IsTrue();
        var uv = new Coordinate3(projected.Parameters.X, projected.Parameters.Y, 0);
        var loop = new LoopRecord([new(null, vertex, false, new SegmentRecord(uv, uv))]);
        var source = planar with { Loops = planar.Loops.SetItem(loopIndex, loop) };
        var (items, exchange) = Write(source);
        var restored = new StepGeometryReader(exchange).ReadPlanarFace(items.Faces.Single());
        var pointLoop = restored.Loops.Single(bound => bound.Vertex.HasValue);
        await Assert.That(restored.Vertices[pointLoop.Vertex!.Value].Point).IsEqualTo(planar.Vertices[vertex].Point);
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "VERTEX_LOOP")).IsEqualTo(1);
    }

    [Test]
    public async Task Should_reject_a_singular_trim_whose_lift_leaves_the_vertex_before_writing()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame, 5));
        var loop = source.Loops.Single();
        var trimIndex = Enumerable.Range(0, loop.Trims.Length).First(i => loop.Trims[i].SingularVertex.HasValue);
        var form = source.Faces.Single().Surface!;
        var chart = SurfaceConverter.ReadSpline(form);
        var (u0, u1) = chart.DomainU;
        var (v0, v1) = chart.DomainV;
        var trim = loop.Trims[trimIndex] with { ParameterCurve = new SegmentRecord(new(u0, v0, 0), new(u1, (v0 + v1) / 2, 0)) };
        var invalid = source with { Loops = [new(loop.Trims.SetItem(trimIndex, trim))] };
        invalid.ValidateTopology();
        var data = new StepPart21Writer();
        await Assert.That(() => new StepGeometryWriter(data).AddBrep(invalid)).Throws<ArgumentException>()
            .WithMessageMatching("*singular trim*");
        await Assert.That(data.Count).IsEqualTo(0);
    }

    private static (BrepRecord Record, Type Support, double Area, double Volume) Source(string key) => key switch
    {
        "sphere" => (BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame, 5)), typeof(SphereSurface3d), 100 * Math.PI, 500 * Math.PI / 3),
        "cone" => (BrepConverter.ToRecord(BrepPrimitives.CreateCone(Frame, 5, 0, 10)), typeof(ConeSurface3d),
            25 * Math.PI * (1 + Math.Sqrt(5)), 250 * Math.PI / 3),
        "spline-pole" => (Fixture(268).ReadSolid(265), typeof(BSplineSurface), 150 + 50 * Math.Sqrt(3), 1000d / 6),
        "horn-sector" => (HornSector(), typeof(BSplineSurface), 25 * Math.PI * Math.PI + 50 * Math.PI, 62.5 * Math.PI * Math.PI),
        _ => throw new ArgumentOutOfRangeException(nameof(key)),
    };

    private static BrepRecord HornSector()
    {
        Frame3d.TryCreate(new(5, 0, 0), new(-1, 0, 0), new(0, 0, -1), out var meridian);
        var profile = new Circle3d(meridian, 5).ToBSplineCurve();
        return BrepConverter.ToRecord(BrepPrimitives.CreateRotationalSweep([profile], default, new(0, 0, 1), 90, capEnds: true));
    }

    private static bool HasSingularTrim(BrepRecord record, FaceRecord face) =>
        face.Loops.Any(index => record.Loops[index].Trims.Any(trim => trim.SingularVertex.HasValue));

    private static Point3d[] PolePoints(BrepRecord record) => record.Loops.SelectMany(loop => loop.Trims)
        .Select(trim => trim.SingularVertex).OfType<int>().Distinct()
        .Select(index => CoordinateConversion.Read(record.Vertices[index].Point)).ToArray();

    private static StepGeometryReader Fixture(ulong? context = null) =>
        new(StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_poles.stp"))), context);

    private static (StepBrepItems Items, StepExchange Exchange) Write(BrepRecord source)
    {
        var data = new StepPart21Writer();
        var items = new StepGeometryWriter(data).AddBrep(source);
        return (items, StepPart21.Parse(data.WriteFile("singular-faces.stp", "AUTOMOTIVE_DESIGN")));
    }

    private static ulong Referenced(StepParameter parameter) => ((Reference)parameter).Id;

    private static IEnumerable<ulong> References(StepParameter parameter) => ((List)parameter).Items.Select(Referenced);

    private static async Task Near(double actual, double expected) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(2e-8 * Math.Abs(expected));
}
