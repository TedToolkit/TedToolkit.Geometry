// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Varies the stock, omitted upright and selection order of SolidCore kernel case fillets/1008.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrayRoundSelectionTests
{
    private const double Radius = 6;
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_follow_the_omitted_back_corner_and_the_inset_perimeter_on_a_translated_rectangle(bool backLeft)
    {
        var (tray, rounds, sharp) = CreateSelection(backLeft);
        Array.Reverse(rounds);
        if (!BrepOperations.TryRoundSelectedEdges(tray, rounds, out var rounded, out var made))
            throw new InvalidOperationException("The reverse pick order must yield a closed fillet.");
        await Assert.That(made.Length).IsEqualTo(10);
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(rounded, validateTopology: true);
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        var edge = result.GetEdge(At(result, sharp));
        var low = edge.Curve.Evaluate(edge.Interval.Min);
        var high = edge.Curve.Evaluate(edge.Interval.Max);
        if (low.Z > high.Z)
            (low, high) = (high, low);
        await Assert.That(low.OffsetFrom(sharp with { Z = 21 + Radius }).Length).IsLessThanOrEqualTo(1e-6);
        await Assert.That(high.OffsetFrom(sharp with { Z = 63 }).Length).IsLessThanOrEqualTo(1e-6);

        // At inset t the section perimeter is length - slope*t. The three
        // quadrants contribute 3π/2 and the two straight cutbacks contribute 2.
        const double width = 105, depth = 63, height = 42;
        const double stockVolume = 123 * 78 * 50;
        const double stockArea = 2 * (123 * 78 + 123 * 50 + 78 * 50);
        const double cutback = 1 - Math.PI / 4;
        const double opening = width * depth - 3 * cutback * Radius * Radius;
        const double length = 2 * (width + depth) - 3 * (2 - Math.PI / 2) * Radius;
        const double slope = 3 * Math.PI / 2 + 2;
        var fill = length * cutback * Radius * Radius - slope * (5d / 6 - Math.PI / 4) * Radius * Radius * Radius;
        var volume = stockVolume - height * opening + fill;
        var band = length * Radius * Math.PI / 2 - slope * Radius * Radius * (Math.PI / 2 - 1);
        var area = stockArea - opening + length * (height - Radius) +
            (width - 2 * Radius) * (depth - 2 * Radius) + band;
        await Assert.That(result.GetVolume(Tolerance)).IsEqualTo(volume).Within(volume * 1e-9);
        await Assert.That(result.GetSurfaceArea(Tolerance)).IsEqualTo(area).Within(area * 1e-9);
    }

    [Test]
    public async Task Should_refuse_a_missing_floor_guide_a_rim_substitution_and_an_inconsistent_or_exhausted_radius()
    {
        var (tray, rounds, sharp) = CreateSelection(backLeft: true);
        var source = BrepConverter.ToKernel(tray, validateTopology: true);
        var fourUprights = rounds.ToArray();
        fourUprights[0] = new(At(source, sharp), Radius);
        var pickedRim = rounds.ToArray();
        pickedRim[^1] = new(At(source, new(25, -24.5, 63)), Radius);
        var different = rounds.ToArray();
        different[2] = new(rounds[2].Edge, Math.BitIncrement(Radius));
        var meeting = Array.ConvertAll(rounds, guide => new BrepEdgeRound(guide.Edge, 63d / 2));
        foreach (var invalid in new[] { fourUprights, pickedRim, different, meeting })
        {
            await Assert.That(BrepOperations.TryRoundSelectedEdges(tray, invalid, out var absent, out var faces)).IsFalse();
            await Assert.That(absent).IsNull();
            await Assert.That(faces.Length).IsEqualTo(0);
        }
    }

    [Test]
    public async Task Should_honour_cancellation_before_applying_the_seven_picks()
    {
        var (tray, rounds, _) = CreateSelection(backLeft: false);
        using var stop = new CancellationTokenSource();
        stop.Cancel();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(tray, rounds, out _, out _, stop.Token))
            .Throws<OperationCanceledException>();
    }

    private static (BrepRecord Tray, BrepEdgeRound[] Rounds, Point3d Sharp) CreateSelection(bool backLeft)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(17, -62, 13)), 123, 78, 50);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(25, -56, 21)), 105, 63, 43);
        var tray = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(stock),
            BrepConverter.ToRecordWithRadialUses(tool), BrepBooleanOperation.Difference)
            ?? throw new InvalidOperationException("The translated pocket cut must succeed.");
        var source = BrepConverter.ToKernel(tray, validateTopology: true);
        Point3d sharp = new(backLeft ? 25 : 130, 7, 42);
        Point3d[] picks =
        [
            new(25, -24.5, 21), new(77.5, -56, 21), new(130, -24.5, 21), new(77.5, 7, 21),
            new(25, -56, 42), new(130, -56, 42), new(backLeft ? 130 : 25, 7, 42),
        ];
        return (tray, Array.ConvertAll(picks, point => new BrepEdgeRound(At(source, point), Radius)), sharp);
    }

    private static BrepEdgeId At(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException($"Missing edge at {point}.");
}
