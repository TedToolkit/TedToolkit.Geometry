// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/write/product.rs::bodies_on_a_layer_are_assigned_to_it.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPresentationLayerWriterTests
{
    /// <summary>Groups shape items across reachable product definitions and emits layers in first-use order.</summary>
    [Test]
    public async Task Should_group_the_pinned_layers_across_reachable_products()
    {
        var record = Box();
        var root = new StepAssemblyProduct("Root",
            [On("A", " Panels  "), On("B", "Frame/Rails"), On("C", ""), On("D", "  ")],
            [new(1, Transform3d.Identity), new(1, Transform3d.Identity)]);
        var child = new StepAssemblyProduct("Child", [On("E", "Panels")]);
        var unreachable = new StepAssemblyProduct("Unreachable", [On("Ghost", "Panels")]);
        var export = StepAssemblyWriter.Write([root, child, unreachable], 0);
        var exchange = StepPart21.Parse(export.Text);
        var layers = ReadLayers(exchange);

        await Assert.That(export.Products[2]).IsNull();
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "NEXT_ASSEMBLY_USAGE_OCCURRENCE"))
            .IsEqualTo(2);
        await Assert.That(layers.Select(layer => layer.Name).SequenceEqual(new[] { "Panels", "Frame/Rails" })).IsTrue();
        var rootBodies = export.Products[0]!.Bodies;
        var childBodies = export.Products[1]!.Bodies;
        await Assert.That(layers[0].Members.SequenceEqual(new[] { rootBodies[0].Solids.Single(), childBodies[0].Solids.Single() }))
            .IsTrue();
        await Assert.That(layers[1].Members.SequenceEqual(rootBodies[1].Solids)).IsTrue();
        await Assert.That(layers.SelectMany(layer => layer.Members).All(id => exchange.Entities[id].Name == "MANIFOLD_SOLID_BREP"))
            .IsTrue();
        await Assert.That(layers.All(layer => layer.Description.Length == 0)).IsTrue();

        StepPartBody On(string name, string layer) => new(record, name) { LayerName = layer };
    }

    /// <summary>Assigns solid and surface-model IDs in body order and excludes individual faces and empty bodies.</summary>
    [Test]
    public async Task Should_assign_only_shape_items_in_the_part_writer()
    {
        var sheetFixture = Path.Combine(AppContext.BaseDirectory, "Reference", "step_faceted.stp");
        var sheet = new StepGeometryReader(StepPart21.Parse(File.ReadAllText(sheetFixture))).ReadPlanarFace(89);
        var empty = new BrepRecord(BrepRecord.CurrentVersion, [], [], [], [], [], []);
        var export = StepPartWriter.Write([
            new(sheet, "Sheet") { LayerName = "Parts" },
            new(Box(), "Solid") { LayerName = "Parts" },
            new(empty, "Empty") { LayerName = "Nothing" },
            new(Box(), "Lower Case") { LayerName = "parts" },
        ]);
        var exchange = StepPart21.Parse(export.Text);
        var layers = ReadLayers(exchange);
        var sheetId = export.Bodies[0].SurfaceModel!.Value;
        var solidId = export.Bodies[1].Solids.Single();
        await Assert.That(layers.Select(layer => layer.Name).SequenceEqual(new[] { "Parts", "parts" })).IsTrue();
        await Assert.That(layers[0].Members.SequenceEqual(new[] { sheetId, solidId })).IsTrue();
        await Assert.That(layers[1].Members.SequenceEqual(export.Bodies[3].Solids)).IsTrue();
        await Assert.That(exchange.Entities[sheetId].Name).IsEqualTo("SHELL_BASED_SURFACE_MODEL");
        await Assert.That(exchange.Entities[solidId].Name).IsEqualTo("MANIFOLD_SOLID_BREP");
    }

    /// <summary>Retains the existing constructor and deconstruction and writes identical output for blank layers.</summary>
    [Test]
    public async Task Should_keep_unassigned_bodies_byte_identical()
    {
        var body = new StepPartBody(Box(), "Box", 1e-5);
        var (record, name, uncertainty) = body;
        var baseline = StepPartWriter.Write([new(record, name, uncertainty)]).Text;
        var blank = StepPartWriter.Write([body with { LayerName = " \t " }]).Text;
        await Assert.That(body.LayerName).IsNull();
        await Assert.That(blank).IsEqualTo(baseline);
        await Assert.That(ReadLayers(StepPart21.Parse(baseline))).IsEmpty();
    }

    private static BrepRecord Box() => BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3));

    private static (string Name, string Description, ulong[] Members)[] ReadLayers(StepExchange exchange) =>
        exchange.Entities.Values.Where(entity => entity.Name == "PRESENTATION_LAYER_ASSIGNMENT")
            .Select(entity => (((StepParameter.Text)entity.Parameters[0]).Value, ((StepParameter.Text)entity.Parameters[1]).Value,
                ((StepParameter.List)entity.Parameters[2]).Items.Select(item => ((StepParameter.Reference)item).Id).ToArray()))
            .ToArray();
}
