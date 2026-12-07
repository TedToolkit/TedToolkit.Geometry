// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::a_solid_is_read_finer_while_its_shortest_edge_is_under_twice_the_stated_tolerance.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFeatureToleranceTests
{
    /// <summary>Reads a closed box at a quarter of its shortest edge when the two endpoint tolerances overlap.</summary>
    [Test]
    [Arguments(.1, .1, false)]
    [Arguments(.5, .5, false)]
    [Arguments(.5000000000005, .5000000000005, false)]
    [Arguments(.51, .25, true)]
    [Arguments(.7, .25, true)]
    public async Task Should_read_at_the_pinned_short_edge_threshold(double stated, double expected, bool refined)
    {
        // Scaling the pinned box to a tenth keeps its uncertainty values inside the importer's range.
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3));
        var encoded = StepPartWriter.Write([new(source, "feature tolerance", stated)]);
        var exchange = StepPart21.Parse(encoded.Text);
        var result = StepGeometryReader.ReadSolids(exchange);

        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        var imported = result.Bodies.Single();
        var context = StepRepresentationContext.Read(exchange, imported.RepresentationContextId!.Value);
        await Assert.That(context.DistanceUncertaintyMillimeters!.Value).IsEqualTo(stated).Within(1e-14);
        await Assert.That(imported.ToleranceMillimeters).IsEqualTo(expected).Within(1e-14);
        if (refined)
            await Assert.That(imported.Notes.Single()).Contains("resolve its short edges");
        else
            await Assert.That(imported.Notes.IsEmpty).IsTrue();

        imported.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(imported.Record, validateTopology: true);
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(solid.GetVolume(1e-8)).IsEqualTo(6).Within(1e-10);
    }

    [Test]
    [Arguments(-1)]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_require_every_refined_edge_tolerance_to_stay_below_the_original_shortest_edge(int side)
    {
        // Adapts the native fine_read_holds control to the same scaled box as the imported cases.
        const double shortest = 1;
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3));
        var tolerance = side switch { -1 => double.BitDecrement(shortest), 0 => shortest, _ => double.BitIncrement(shortest) };
        var candidate = record with { Edges = record.Edges.SetItem(0, record.Edges[0] with { Tolerance = tolerance }) };

        var blocker = StepGeometryReader.GetFinerReadBlockingTolerance(candidate, shortest);
        await Assert.That(blocker).IsEqualTo(side < 0 ? null : (double?)tolerance);
    }
}
