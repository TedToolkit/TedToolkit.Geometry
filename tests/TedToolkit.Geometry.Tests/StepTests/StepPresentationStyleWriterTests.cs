// Adapts solidcore-step/src/write/product.rs::see_through_transparency_is_written_inside_a_rendering_style
// and bad_colours_and_faces_are_refused.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPresentationStyleWriterTests
{
    [Test]
    [Arguments(0f)]
    [Arguments(.3f)]
    [Arguments(.5f)]
    [Arguments(1f)]
    public async Task Should_write_transparency_inside_the_rendering_properties_of_a_body(float opacity)
    {
        var color = new StepSurfaceColor(.1f, .2f, .6f, opacity, "Glass");
        var body = new StepPartBody(Box(), "B") { Color = color };
        var export = StepPartWriter.Write([body]);
        var exchange = StepPart21.Parse(export.Text);
        var structure = StepProductStructure.Read(exchange);
        var style = structure.Styles.Single();
        await Assert.That(style.ItemId).IsEqualTo(export.Bodies.Single().Solids.Single());
        await AssertStyle(style, color);
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "SURFACE_STYLE_TRANSPARENT"))
            .IsEqualTo(opacity < 1 ? 1 : 0);
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "SURFACE_STYLE_RENDERING_WITH_PROPERTIES"))
            .IsEqualTo(opacity < 1 ? 1 : 0);

        var side = exchange.Entities.Values.Single(entity => entity.Name == "SURFACE_SIDE_STYLE");
        var members = ReferencedItems(exchange, side.Parameters[1]).ToArray();
        await Assert.That(members.Length).IsEqualTo(opacity < 1 ? 2 : 1);
        await Assert.That(members[0].Name).IsEqualTo("SURFACE_STYLE_FILL_AREA");
        if (opacity < 1)
        {
            var rendering = members[1];
            await Assert.That(rendering.Name).IsEqualTo("SURFACE_STYLE_RENDERING_WITH_PROPERTIES");
            await Assert.That(rendering.Parameters[0]).IsEqualTo(new Enumeration("NORMAL_SHADING"));
            var property = ReferencedItems(exchange, rendering.Parameters[2]).Single();
            await Assert.That(property.Name).IsEqualTo("SURFACE_STYLE_TRANSPARENT");
            await Assert.That(property.Parameters[0].AsNumber()!.Value).IsEqualTo(1.0 - opacity);
            var rgb = exchange.Entities.Values.Single(entity => entity.Name == "COLOUR_RGB");
            await Assert.That(rendering.Parameters[1]).IsEqualTo(new Reference(rgb.Id));
            await Assert.That(members[0].Id < property.Id && property.Id < rendering.Id && rendering.Id < side.Id).IsTrue();
        }

        await AssertPresentation(structure, export.ShapeRepresentationId);
    }

    [Test]
    public async Task Should_style_the_solid_surface_model_and_authored_faces_once_per_shared_product()
    {
        var glass = new StepSurfaceColor(.1f, .2f, .6f, .5f, "Glass");
        var opaque = new StepSurfaceColor(.1f, .2f, .6f, 1, "Glass");
        var sheet = new StepGeometryReader(StepPart21.Parse(File.ReadAllText(
            Path.Combine(AppContext.BaseDirectory, "Reference", "step_faceted.stp")))).ReadPlanarFace(89);
        var box = Box();
        var last = box.Faces.Length - 1;
        var solidBody = new StepPartBody(box, "Solid")
        {
            Color = glass,
            FaceColors = [new(last, glass), new(0, opaque), new(last, glass)],
            LayerName = "Panels",
        };
        var sheetBody = new StepPartBody(sheet, "Sheet") { Color = glass };
        var assembly = new StepAssemblyProduct("Assembly", Children: [new(1, Transform3d.Identity), new(1, Transform3d.Identity)]);
        var part = new StepAssemblyProduct("Part", [solidBody, sheetBody]);
        var export = StepAssemblyWriter.Write([assembly, part], 0);
        var structure = StepProductStructure.Read(StepPart21.Parse(export.Text));
        var items = export.Products[1]!.Bodies;
        var styles = structure.Styles;

        ulong[] targets = [items[0].Solids.Single(), items[0].Faces[last], items[0].Faces[0], items[0].Faces[last],
            items[1].SurfaceModel!.Value];
        await Assert.That(styles.Select(style => style.ItemId).SequenceEqual(targets)).IsTrue();
        for (var i = 0; i < targets.Length; i++)
            await AssertStyle(styles[i], i == 2 ? opaque : glass);
        await Assert.That(styles.Select(style => style.EntityId).Distinct().Count()).IsEqualTo(targets.Length);

        // The shared style chains differ by opacity, while each attachment has its own instance.
        var exchange = structure.Exchange;
        var assignments = styles.Select(style => ReferencedItems(exchange, exchange.Entities[style.EntityId].Parameters[1]).Single().Id).ToArray();
        await Assert.That(assignments.Where((_, index) => index != 2).Distinct().Count()).IsEqualTo(1);
        await Assert.That(assignments.Distinct().Count()).IsEqualTo(2);
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "COLOUR_RGB")).IsEqualTo(1);
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "SURFACE_STYLE_TRANSPARENT")).IsEqualTo(1);
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "SURFACE_STYLE_RENDERING_WITH_PROPERTIES")).IsEqualTo(1);
        await AssertPresentation(structure, export.RootShapeRepresentationId);
        var presentation = exchange.Entities.Values.Single(entity => entity.Name == "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION");
        var layer = exchange.Entities.Values.Single(entity => entity.Name == "PRESENTATION_LAYER_ASSIGNMENT");
        await Assert.That(presentation.Id < layer.Id).IsTrue();
    }

    [Test]
    public async Task Should_refuse_out_of_range_colors_and_face_indices_before_export()
    {
        var body = new StepPartBody(Box(), "B");
        var valid = new StepSurfaceColor(0, .5f, 1, .25f);
        var last = body.Record.Faces.Length - 1;
        var accepted = StepPartWriter.Write([body with { Color = valid, FaceColors = [new(last, valid)] }]);
        await Assert.That(StepProductStructure.Read(StepPart21.Parse(accepted.Text)).Styles.Length).IsEqualTo(2);
        StepSurfaceColor[] invalid =
        [
            valid with { Red = float.NaN },
            valid with { Red = 1.5f },
            valid with { Green = -.1f },
            valid with { Blue = float.PositiveInfinity },
            valid with { Opacity = float.NaN },
            valid with { Opacity = 2 },
            valid with { Opacity = -1 },
            valid with { Opacity = float.PositiveInfinity },
        ];
        foreach (var color in invalid)
        {
            await Assert.That(() => StepPartWriter.Write([body with { Color = color }])).Throws<ArgumentException>();
            await Assert.That(() => StepPartWriter.Write([body with { FaceColors = [new(0, color)] }])).Throws<ArgumentException>();
        }
        await Assert.That(() => StepPartWriter.Write([body with { FaceColors = [new(last + 1, valid)] }])).Throws<ArgumentException>();
        await Assert.That(() => StepPartWriter.Write([body with { FaceColors = [new(-1, valid)] }])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_leave_default_output_unstyled_and_skip_colors_of_unreachable_products_and_empty_records()
    {
        var body = new StepPartBody(Box(), "B");
        var (record, name, uncertainty) = body;
        var original = StepPartWriter.Write([new(record, name, uncertainty)]);
        var unstyled = StepPartWriter.Write([body with { Color = null, FaceColors = [] }]);
        await Assert.That(unstyled.Text).IsEqualTo(original.Text);

        var empty = new BrepRecord(BrepRecord.CurrentVersion, [], [], [], [], [], []);
        var emptyBody = new StepPartBody(empty, "Empty") { Color = new(0, .5f, 1, .25f) };
        var reachable = new StepAssemblyProduct("Part", [body, emptyBody]);
        var unreachable = new StepAssemblyProduct("Unused", [body with { Color = new(float.NaN, 0, 0) }]);
        var export = StepAssemblyWriter.Write([reachable, unreachable], 0);
        var structure = StepProductStructure.Read(StepPart21.Parse(export.Text));
        await Assert.That(structure.Styles.IsEmpty).IsTrue();
        await Assert.That(export.Products[1]).IsNull();
        await Assert.That(structure.Exchange.Entities.Values.Any(entity =>
            entity.Name == "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION")).IsFalse();
    }

    private static async Task AssertStyle(StepStyledItem styled, StepSurfaceColor color)
    {
        await Assert.That(styled.Name).IsEqualTo("color");
        await Assert.That(styled.OverridesId).IsNull();
        var style = styled.SurfaceStyles.Single();
        var expected = new StepStyleColor.Rgb(color.Name, new StepRgb(color.Red, color.Green, color.Blue));
        await Assert.That(style.Side).IsEqualTo(StepSurfaceStyleSide.Both);
        await Assert.That(style.Fill).IsEqualTo((StepStyleColor)expected);
        if (color.Opacity < 1)
        {
            await Assert.That(style.Rendering).IsEqualTo((StepStyleColor)expected);
            await Assert.That(style.Transparency!.Value).IsEqualTo(1.0 - color.Opacity);
        }
        else
        {
            await Assert.That(style.Rendering).IsNull();
            await Assert.That(style.Transparency).IsNull();
        }
    }

    private static async Task AssertPresentation(StepProductStructure structure, ulong rootShapeId)
    {
        var exchange = structure.Exchange;
        var presentation = exchange.Entities.Values.Single(entity => entity.Name == "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION");
        await Assert.That(ReferencedItems(exchange, presentation.Parameters[1]).Select(entity => entity.Id)
            .SequenceEqual(structure.Styles.Select(style => style.EntityId))).IsTrue();
        await Assert.That(presentation.Parameters[2]).IsEqualTo(exchange.Entities[rootShapeId].Parameters[2]);
    }

    private static IEnumerable<StepEntity> ReferencedItems(StepExchange exchange, StepParameter parameter) =>
        ((List)parameter).Items.Select(item => exchange.Entities[((Reference)item).Id]);

    private static BrepRecord Box() => BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
}
