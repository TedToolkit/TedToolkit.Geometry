using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPartWriterTests
{
    [Test]
    public async Task Should_write_a_part_with_body_contexts_and_keep_the_input_face_maps()
    {
        var box = Box();
        var loose = box with { Vertices = box.Vertices.SetItem(0, box.Vertices[0] with { Tolerance = .3 }) };
        var sheet = Fixture("step_faceted").ReadPlanarFace(89);
        StepPartBody[] bodies = [new(box, "Tight", .01), new(loose, "Loose", .01), new(box, "Twin", .01),
            new(box, "Third", .01), new(Empty(), "Empty", .01), new(sheet, "Sheet", .04)];
        var header = new StepHeader { FileName = "Gauge.STp", Authors = ["A'uthor"], Organizations = ["Geometry"],
            Timestamp = "2026-11-25T09:10:11Z", Descriptions = ["Gauge components"] };
        var written = StepPartWriter.Write(bodies, header);
        var exchange = StepPart21.Parse(written.Text);
        var rust = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");

        var root = exchange.Entities[written.ShapeRepresentationId];
        var definition = exchange.Entities.Values.Single(entity => entity.Name == "SHAPE_DEFINITION_REPRESENTATION");
        await Assert.That(Referenced(definition.Parameters[1])).IsEqualTo(root.Id);
        await Assert.That(root.Name).IsEqualTo("SHAPE_REPRESENTATION");
        await Assert.That(((Text)root.Parameters[0]).Value).IsEqualTo("Gauge");
        await Assert.That(exchange.Entities.Values.Single(entity => entity.Name == "PRODUCT").Parameters[1]).IsEqualTo(root.Parameters[0]);
        await Assert.That(exchange.Header.FileName).IsEqualTo(header.FileName);
        await Assert.That(exchange.Header.Timestamp).IsEqualTo(header.Timestamp);
        await Assert.That(exchange.Header.Authors.Single()).IsEqualTo("A'uthor");
        await Assert.That(exchange.Header.Organizations.Single()).IsEqualTo("Geometry");
        await Assert.That(exchange.Header.Descriptions.Single()).IsEqualTo("Gauge components");
        await Assert.That(exchange.Header.ImplementationLevel).IsEqualTo("2;1");
        await Assert.That(exchange.Header.Schemas.Single()).IsEqualTo("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }");
        await Assert.That(written.Text.Contains("'A''uthor'", StringComparison.Ordinal)).IsEqualTo(rust["part-root"][3] == 1);
        await Assert.That(((Text)root.Parameters[0]).Value == "Gauge").IsEqualTo(rust["part-root"][2] == 1);
        var rootContext = StepRepresentationContext.Read(exchange, Referenced(root.Parameters[2]));
        await Assert.That(rootContext.DistanceUncertaintyMillimeters).IsEqualTo(rust["part-root"][0]);
        var contextCount = exchange.Entities.Values.Count(entity => entity.FindRecord("GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT") is not null);
        await Assert.That(contextCount).IsEqualTo((int)rust["part-root"][1]);

        var relationships = exchange.Entities.Values.Where(entity => entity.Name == "SHAPE_REPRESENTATION_RELATIONSHIP").ToArray();
        var stations = new List<double>();
        var contexts = new Dictionary<double, ulong>();
        foreach (var relationship in relationships)
        {
            await Assert.That(Referenced(relationship.Parameters[2])).IsEqualTo(root.Id);
            var representation = exchange.Entities[Referenced(relationship.Parameters[3])];
            var contextId = Referenced(representation.Parameters[2]);
            var reader = new StepGeometryReader(exchange, contextId);
            await Assert.That(reader.Context.MillimetersPerLengthUnit).IsEqualTo(1d);
            await Assert.That(reader.Context.RadiansPerAngleUnit).IsEqualTo(1d);
            var uncertainty = reader.Context.DistanceUncertaintyMillimeters!.Value;
            if (contexts.TryGetValue(uncertainty, out var previouslySeen))
                await Assert.That(contextId).IsEqualTo(previouslySeen);
            else
                contexts.Add(uncertainty, contextId);
            var items = References(representation.Parameters[1]).ToArray();
            await Assert.That(items[^1]).IsEqualTo(References(root.Parameters[1]).Single());
            var solid = representation.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION";
            stations.AddRange([solid ? 1 : 2, uncertainty, items.Length - 1]);
            foreach (var item in items[..^1])
            {
                var itemName = ((Text)exchange.Entities[item].Parameters[0]).Value;
                var index = Array.FindIndex(bodies, body => body.Name == itemName);
                stations.Add(index);
                var bodyItems = written.Bodies[index];
                await Assert.That(item).IsEqualTo(solid ? bodyItems.Solids.Single() : bodyItems.SurfaceModel!.Value);
                var body = solid ? reader.ReadSolid(item) : reader.ReadSurfaceModel(item).Single();
                var measures = BrepOperations.Measure(body);
                await Assert.That(measures.SurfaceArea).IsEqualTo(solid ? 600d : 84d).Within(1e-8);
                await Assert.That(measures.Volume).IsEqualTo(solid ? 1000d : 0d).Within(1e-8);
            }
        }
        var referenceRuns = rust["part-representations"];
        await Assert.That(stations.Count).IsEqualTo(referenceRuns.Length);
        for (var i = 0; i < stations.Count; i++)
            await Assert.That(stations[i]).IsEqualTo(referenceRuns[i]);
        await Assert.That(written.Bodies.Length).IsEqualTo(bodies.Length);
        var seenFaces = new HashSet<ulong>();
        for (var i = 0; i < bodies.Length; i++)
        {
            await Assert.That(written.Bodies[i].Faces.Length).IsEqualTo((int)rust["part-face-counts"][i]);
            foreach (var face in written.Bodies[i].Faces)
            {
                await Assert.That(exchange.Entities[face].Name).IsEqualTo("ADVANCED_FACE");
                await Assert.That(seenFaces.Add(face)).IsTrue();
            }
        }
    }

    [Test]
    public async Task Should_share_one_context_when_bodies_have_equal_uncertainty()
    {
        var box = Box();
        var export = StepPartWriter.Write([new(box, "First"), new(box, "Second")], new StepHeader { FileName = ".STEP" });
        var exchange = StepPart21.Parse(export.Text);
        var root = exchange.Entities[export.ShapeRepresentationId];
        var bodyRepresentation = exchange.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        await Assert.That(root.Parameters[0]).IsEqualTo(new Text("Part"));
        await Assert.That(Referenced(root.Parameters[2])).IsEqualTo(Referenced(bodyRepresentation.Parameters[2]));
        var shapeItems = References(bodyRepresentation.Parameters[1]).ToArray();
        await Assert.That(shapeItems[0]).IsEqualTo(export.Bodies[0].Solids.Single());
        await Assert.That(shapeItems[1]).IsEqualTo(export.Bodies[1].Solids.Single());
        // The pinned reader gives the context-free fixture a 0.001 mm working allowance.
        // The part writer carries that allowance into the common representation context.
        await Assert.That(box.Tolerance).IsEqualTo(0.001);
        await Assert.That(StepRepresentationContext.Read(exchange, Referenced(root.Parameters[2])).DistanceUncertaintyMillimeters).IsEqualTo(0.001);
    }

    [Test]
    public async Task Should_match_solidcore_refusal_of_an_empty_part_and_nonfinite_geometry()
    {
        var rust = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        var expected = rust["part-refusals"];
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(expected[1]).IsEqualTo(1d);
        await Assert.That(() => StepPartWriter.Write([new(Empty())])).Throws<ArgumentException>();
        var box = Box();
        var invalid = box with { Vertices = box.Vertices.SetItem(0, box.Vertices[0] with { Point = new(double.NaN, 0, 0) }) };
        await Assert.That(() => StepPartWriter.Write([new(invalid)])).Throws<ArgumentException>();
    }

    private static BrepRecord Box() => Fixture("step_voids").ReadShell(10);

    private static BrepRecord Empty() => new(BrepRecord.CurrentVersion, [], [], [], [], [], []);

    private static StepGeometryReader Fixture(string name) =>
        new(StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", $"{name}.stp"))));

    private static ulong Referenced(StepParameter parameter) => ((Reference)parameter).Id;

    private static IEnumerable<ulong> References(StepParameter parameter) => ((List)parameter).Items.Select(Referenced);
}
