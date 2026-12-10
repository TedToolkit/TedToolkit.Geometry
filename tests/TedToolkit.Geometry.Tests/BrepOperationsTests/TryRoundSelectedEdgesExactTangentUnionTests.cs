// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the exact tangent control in SolidCore #20421.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesExactTangentUnionTests
{
    /// <summary>Rounds the tangent ends of a public cylinder and block union on their held generators.</summary>
    [Test]
    public Task Should_round_both_rim_arcs_when_the_union_cap_is_exactly_tangent() =>
        AssertRound(0, 49687.360127462);

    /// <summary>Rounds the held generator with the original cap just outside the cylinder tangent plane.</summary>
    [Test]
    public Task Should_round_both_rim_arcs_when_the_union_cap_is_outside_the_tangent_plane() =>
        AssertRound(-1e-7, 49687.360253022285);

    /// <summary>Preserves the original box corners at a one-micrometre outward cap offset.</summary>
    [Test]
    public Task Should_round_both_rim_arcs_after_holding_the_outward_micrometre_corners() =>
        AssertRound(-1e-6, 49687.36138306564, 49657.77070462769);

    /// <summary>Rounds both held rims after a displaced box contact is imprinted.</summary>
    [Test]
    [Arguments(-1e-9, 49687.36012871801, 49657.76945587769)]
    [Arguments(-9e-6, 49687.37142786877, 49657.780704627694)]
    public Task Should_round_both_rim_arcs_after_holding_displaced_box_corners(double inset,
        double expectedVolume, double expectedStockVolume) => AssertRound(inset, expectedVolume, expectedStockVolume);

    /// <summary>Builds both low-end ribs when the outward box panel and the cylinder generator are separate.</summary>
    [Test]
    public Task Should_round_both_rim_arcs_when_the_outward_box_has_a_separate_terminal_edge() =>
        AssertRound(-1.1e-5, 49687.37393905864, 49657.78320462769, separated: true);

    /// <summary>Rounds the held generator when the original cap is just inside the cylinder tangent plane.</summary>
    [Test]
    [Arguments(1e-10, 49687.360127355765, 49657.76945452161)]
    [Arguments(1e-9, 49687.36012621209, 49657.76945338296)]
    [Arguments(1e-7, 49687.36000190643, 49657.76932963148)]
    [Arguments(1e-6, 49687.358871952936, 49657.768204711276)]
    [Arguments(9e-6, 49687.3488294937, 49657.75820687781)]
    [Arguments(1e-5, 49687.347574309744, 49657.75695726307)]
    public Task Should_round_both_rim_arcs_when_the_union_cap_is_inside_the_tangent_plane(double inset,
        double expectedVolume, double expectedStockVolume) => AssertRound(inset, expectedVolume, expectedStockVolume);

    /// <summary>Preserves the nominal contact when the Boolean operands exchange order.</summary>
    [Test]
    public async Task Should_union_at_the_nominal_contact_with_the_box_first()
    {
        const double expectedVolume = 49657.75695726307;
        var cylinderFirst = await ReadCheckedStock(BuildStock(1e-5));
        var boxFirst = await ReadCheckedStock(BuildStock(1e-5, boxFirst: true));
        await Assert.That(boxFirst.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(boxFirst.GetVolume(1e-10)).IsEqualTo(expectedVolume).Within(1e-9 * expectedVolume);
        var expectedArea = cylinderFirst.GetSurfaceArea(1e-8);
        await Assert.That(boxFirst.GetSurfaceArea(1e-8)).IsEqualTo(expectedArea).Within(1e-8 * expectedArea);
    }

    private static async Task AssertRound(double inset, double expectedVolume, double? expectedStockVolume = null, bool separated = false)
    {
        const double relativeTolerance = 1e-9;
        var stock = BuildStock(inset);
        var source = await ReadCheckedStock(stock, separated ? (8, 19, 13) : (7, 15, 10));
        if (expectedStockVolume is { } stockVolume)
            await Assert.That(source.GetVolume(1e-10)).IsEqualTo(stockVolume).Within(stockVolume * relativeTolerance);

        var high = FindRim(new(8.83883476, 8.83883476, 25));
        var low = FindRim(new(8.83883476, -8.83883476, 25));
        await Assert.That(high != low).IsTrue();
        var former = FindNegativeGenerator(source, 25);

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, [new(high, 2), new(low, 2)], out var rounded, out var created);
        await Assert.That(accepted).IsTrue();
        var record = rounded ?? throw new InvalidOperationException("The tangent rim pair must return a solid.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var extended = FindNegativeGenerator(result, 27);
        await Assert.That(extended.Tolerance).IsEqualTo(former.Tolerance);
        await Assert.That(extended.Interval.Min).IsEqualTo(former.Interval.Min);
        await Assert.That(extended.Interval.Max).IsEqualTo(former.Interval.Max + 2d / 25).Within(1e-10);

        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length))
            .IsEqualTo(separated ? (10, 24, 16) : (9, 20, 13));
        await Assert.That(created.Length).IsEqualTo(2);
        await Assert.That(result.GetVolume(1e-10)).IsEqualTo(expectedVolume).Within(expectedVolume * relativeTolerance);

        BrepEdgeId FindRim(Point3d point) =>
            source.ClosestEdgeTo(point) is { Edge: { } edge, Distance: < 1e-7 } ? edge :
                throw new InvalidOperationException("The native physical query did not identify a rim.");
    }

    private static BrepRecord BuildStock(double inset, bool boxFirst = false)
    {
        var (sin, cos) = Math.SinCos(.6131);
        if (!Frame3d.TryCreateOrthonormal(default, new(cos, sin, 0), new(-sin, cos, 0), out var frame))
            throw new InvalidOperationException("The native cylinder seam cannot be represented.");
        var cylinder = BrepPrimitives.CreateCylinder(frame, 12.5, 50);
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -12.5 + inset, 0)), 50, 25 - inset, 25);
        var cylinderRecord = BrepConverter.ToRecordWithRadialUses(cylinder);
        var blockRecord = BrepConverter.ToRecordWithRadialUses(block);
        return boxFirst
            ? BrepOperations.Boolean(blockRecord, cylinderRecord, BrepBooleanOperation.Union)
            : BrepOperations.Boolean(cylinderRecord, blockRecord, BrepBooleanOperation.Union);
    }

    private static async Task<Brep> ReadCheckedStock(BrepRecord stock, (int Faces, int Edges, int Vertices)? topology = null)
    {
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        if (topology is { } expected)
            await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo(expected);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        return source;
    }

    private static BrepEdge FindNegativeGenerator(Brep body, double endZ)
    {
        var start = new Point3d(0, -12.5, 0);
        var end = new Point3d(0, -12.5, endZ);
        return Enumerable.Range(0, body.Edges.Length).Select(i => body.GetEdge(new(i))).Single(edge =>
            edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(start).Length < 1e-10 &&
            edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).OffsetFrom(end).Length < 1e-10);
    }
}
