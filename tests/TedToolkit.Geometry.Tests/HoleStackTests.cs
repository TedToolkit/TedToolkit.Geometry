// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class HoleStackTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly HoleStackTolerances Tolerances = new(.05, .1);
    private static readonly HoleStackOptionsRecord Options = new(.05, .1);

    [Test]
    [Arguments("arr-empty")]
    [Arguments("arr-coaxial")]
    [Arguments("arr-offset")]
    [Arguments("arr-offset-wide")]
    [Arguments("arr-gap")]
    [Arguments("arr-gap-wide")]
    [Arguments("arr-counterbore")]
    [Arguments("arr-two-stacks")]
    [Arguments("arr-clevis")]
    [Arguments("arr-round-slot")]
    [Arguments("arr-slot-shared")]
    [Arguments("arr-slot-chain")]
    [Arguments("arr-slot-far-round")]
    public async Task Should_match_stack_positions_layer_order_and_opening_ids(string key)
    {
        var lower = Bore(0, 0, 0, 0, 2, 5);
        var chain = new[] { 0d, 5, 10, 15 }.Select(x => Slot(x, 10, 0, 3, X)).ToImmutableArray();
        ImmutableArray<HoleStackBore>[] bodies = key switch
        {
            "arr-empty" => [],
            "arr-coaxial" => [[Bore(20, 15, 0, 0, 2, 5.2)], [Bore(20, 15, 2, 0, 3, 5.2)],
                [Bore(20, 15, 5, -2, 0, 5.2) with { Axis = new(0, 0, -1) }]],
            "arr-offset" or "arr-offset-wide" => [[lower], [Bore(.2, 0, 2, 0, 2, 5)]],
            "arr-gap" or "arr-gap-wide" => [[lower], [Bore(0, 0, 3, 0, 2, 5)]],
            "arr-counterbore" => [[Bore(0, 0, 0, 0, .8, 5), Bore(0, 0, .8, 0, 1.2, 9)], [Bore(0, 0, 2, 0, 2, 5.5)]],
            "arr-two-stacks" => [[lower, Bore(0, 0, 10, 0, 2, 5)], [Bore(0, 0, 2, 0, 2, 5), Bore(0, 0, 12, 0, 2, 5)]],
            "arr-clevis" => [[lower, Bore(0, 0, 4, 0, 2, 5)], [Bore(0, 0, 2, 0, 2, 5.5)]],
            "arr-round-slot" => [[Slot(20, 15, 0, 3, Y)], [Bore(20, 17, 3, 0, 2, 6)]],
            "arr-slot-shared" => [[Slot(10, 10, 0, 3, X)], [Slot(11, 10, 0, 3, X)]],
            "arr-slot-chain" => [chain, chain],
            "arr-slot-far-round" => [[Slot(0, 10, 0, 2, X), Bore(0, 9.94, 100, 0, 2, 6)], [Slot(0, 10.09, 2, 2, X)]],
            _ => throw new InvalidOperationException("Unknown layout fixture."),
        };
        var tolerances = key switch
        {
            "arr-offset-wide" => Tolerances with { AxisTolerance = .3 },
            "arr-gap-wide" => Tolerances with { TouchingTolerance = 1 },
            _ => Tolerances,
        };
        var result = HoleStacking.Arrange(bodies, tolerances);
        await Compare(key, Flatten(result));
        foreach (var stack in result.Stacks)
        {
            await Assert.That(stack.Layers.Select(layer => layer.Body).Distinct().Count()).IsGreaterThan(1);
            await Assert.That(stack.End.OffsetFrom(stack.Start).Subtract(stack.Axis.Scale(stack.Grip)).Length).IsLessThan(1e-10);
        }
    }

    [Test]
    public async Task Should_refuse_the_native_comparison_limit_and_respect_cancellation()
    {
        var dense = Enumerable.Range(0, 2000).Select(z => Bore(0, 0, z, 0, .1, 5)).ToImmutableArray();
        var neighbor = Enumerable.Range(0, 2000).Select(z => Bore(.1, 0, z, 0, .1, 5)).ToImmutableArray();
        await Assert.That((await Native())["arr-comparison-limit"][0]).IsEqualTo(-1);
        await Assert.That(() => HoleStacking.Arrange([dense, neighbor], Tolerances)).Throws<InvalidOperationException>();
        await Assert.That(() => HoleStacking.Arrange([dense, neighbor], Tolerances, new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => HoleStackOperations.Find([], Options, new(true))).Throws<OperationCanceledException>();
        var model = RoundPlate(0, 2, 0, 1.5);
        var record = BrepConverter.ToRecord(model);
        var oversized = record with { Faces = [.. Enumerable.Repeat(record.Faces[0], 20_001)] };
        await Assert.That((await Native())["rec-face-limit"][0]).IsEqualTo(-1);
        await Assert.That(() => HoleStackOperations.Find([oversized], Options)).Throws<InvalidOperationException>();
    }

    [Test]
    [Arguments("rec-boss")]
    [Arguments("rec-round")]
    [Arguments("rec-plates")]
    [Arguments("rec-diameter")]
    [Arguments("rec-obround")]
    [Arguments("rec-round-obround")]
    [Arguments("rec-filter-slot")]
    [Arguments("rec-split-round")]
    [Arguments("rec-unpaired-wall")]
    [Arguments("rec-countersink")]
    [Arguments("rec-drill-point")]
    public async Task Should_read_inward_round_walls_slots_and_extensions_through_record(string key)
    {
        Brep[] bodies = key switch
        {
            "rec-boss" => [BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3)],
            "rec-round" => [RoundPlate(0, 2, 0, 1.5)],
            "rec-plates" or "rec-diameter" => [RoundPlate(0, 2, 0, 1.5), RoundPlate(2, 5, 0, 2.5)],
            "rec-obround" => [SlotPlate()],
            "rec-round-obround" or "rec-filter-slot" => [SlotPlate(), RoundPlate(2, 4, 2, 3)],
            "rec-split-round" => [ProfilePlate([new ProfileArc(default, 3, Math.PI / 2, -Math.PI),
                new ProfileArc(default, 3, -Math.PI / 2, -Math.PI)])],
            "rec-unpaired-wall" => [ProfilePlate([new ProfileLine(new(-3, 3), new(-3, -3)),
                new ProfileArc(new(-3, 0), 3, -Math.PI / 2, -Math.PI)])],
            "rec-countersink" => [DrillWithCone(countersink: true)],
            "rec-drill-point" => [DrillWithCone(countersink: false)],
            _ => throw new InvalidOperationException("Unknown portable fixture."),
        };
        var options = key switch
        {
            "rec-diameter" => Options with { DiameterRanges = [new(3, 3)] },
            "rec-filter-slot" => Options with { IncludeSlots = false },
            _ => Options,
        };
        options = JsonSerializer.Deserialize<HoleStackOptionsRecord>(JsonSerializer.Serialize(options));
        var records = bodies.Select(BrepConverter.ToRecordWithRadialUses).ToArray();
        var result = HoleStackOperations.Find(records, options);
        var restored = JsonSerializer.Deserialize<HoleStackResultRecord>(JsonSerializer.Serialize(result))!;
        await Compare(key, Flatten(restored));
    }

    private static Brep RoundPlate(double start, double end, double x, double radius) =>
        BrepPrimitives.CreateCylindricalBox(Frame3d.Identity.Translate(new(x, 0, start)), end - start, radius, 10, 0, 360);

    private static Brep SlotPlate() => ProfilePlate(
    [
        new ProfileLine(new(-3, 3), new(3, 3)), new ProfileArc(new(3, 0), 3, Math.PI / 2, -Math.PI),
        new ProfileLine(new(3, -3), new(-3, -3)), new ProfileArc(new(-3, 0), 3, -Math.PI / 2, -Math.PI),
    ]);

    private static Brep ProfilePlate(ImmutableArray<PlanarProfileSegment> hole)
    {
        var outline = new PlanarProfileLoop(
        [
            new ProfileLine(new(-12, -12), new(12, -12)), new ProfileLine(new(12, -12), new(12, 12)),
            new ProfileLine(new(12, 12), new(-12, 12)), new ProfileLine(new(-12, 12), new(-12, -12)),
        ]);
        return BrepPrimitives.CreateProfilePrism(new(outline, [new(hole)]), Frame3d.Identity, 0, 2);
    }

    private static Brep DrillWithCone(bool countersink)
    {
        Point3d[] profile = countersink
            ? [new(2, 0, 0), new(8, 0, 0), new(8, 0, 5), new(10d / 3, 0, 5), new(2, 0, 3)]
            : [new(2, 0, 0), new(8, 0, 0), new(8, 0, 5), new(0, 0, 5), new(0, 0, 4), new(2, 0, 3)];
        var meridian = profile.Select((point, i) => new LineSegment3d(point, profile[(i + 1) % profile.Length]).ToBSplineCurve()).ToArray();
        return BrepPrimitives.CreateRotationalSweep(meridian, default, Z, 360);
    }

    private static HoleStackBore Bore(double x, double y, double z, double low, double high, double diameter) =>
        new(new(x, y, z), Z, diameter, new(low, high));

    private static HoleStackBore Slot(double x, double y, double z, double depth, Vector3d along) =>
        Bore(x, y, z, 0, depth, 6) with { Slot = new HoleStackSlot(12, along) };

    private static double[] Flatten(HoleStackResult result)
    {
        var portable = HoleStackConverter.ToRecord(result);
        return Flatten(portable, result.Stacks.Select(stack => stack.Layers.Select(layer => layer.Bore).ToArray()).ToArray());
    }

    private static double[] Flatten(HoleStackResultRecord result, int[][]? boreIds = null)
    {
        List<double> output = [result.Stacks.Length, result.Unstacked.Length];
        for (var i = 0; i < result.Stacks.Length; i++)
        {
            var stack = result.Stacks[i];
            output.AddRange([.. Values(stack.Axis), .. Values(stack.Start), .. Values(stack.End), stack.Grip, stack.Layers.Length]);
            for (var j = 0; j < stack.Layers.Length; j++)
            {
                var layer = stack.Layers[j];
                output.AddRange([layer.Body, layer.Diameter, layer.AxialSpan.Start, layer.AxialSpan.End]);
                if (boreIds is not null)
                    output.Add(boreIds[i][j]);
                WriteSlot(layer.Slot);
            }
        }
        foreach (var bore in result.Unstacked)
        {
            output.AddRange([bore.Body, bore.Diameter, bore.Depth, .. Values(bore.Entry), .. Values(bore.Axis)]);
            WriteSlot(bore.Slot);
        }
        return [.. output];

        void WriteSlot(HoleStackSlotRecord? slot)
        {
            output.Add(slot.HasValue ? 1 : 0);
            if (slot is not { } obround)
                return;
            output.Add(obround.Length);
            var dir = Values(obround.Along);
            var sign = dir.FirstOrDefault(x => Math.Abs(x) > 1e-12) < 0 ? -1 : 1;
            output.AddRange(dir.Select(x => sign * x));
        }
    }

    private static double[] Values(Coordinate3 v) => [v.X, v.Y, v.Z];

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("hole_stacks", "TEDTOOLKIT_HOLE_STACKS_REFERENCE");

    private static async Task Compare(string key, double[] actual)
    {
        var expected = (await Native())[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-8).Because($"{key}, value {i}");
    }
}
