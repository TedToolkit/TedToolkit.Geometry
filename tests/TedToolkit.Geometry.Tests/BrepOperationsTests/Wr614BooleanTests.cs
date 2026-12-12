// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore/tests/wr_614_coincident_strip_crossing.rs and the boolean.api_brep measured strip goldens.

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class Wr614BooleanTests
{
    private const double Side = 4;
    private const double Slope = 0.1;
    private const double PocketOffset = 1e-5;
    private const double NativeZone = 1e-5;
    private const double RelativeAccuracy = 1e-6;
    // Two toleranced cap corners can each move two incident linear trims by a model zone.
    private const double CapAreaAllowance = 2 * Side * NativeZone;

    /// <summary>Verifies that a real exit beside a through pocket or reentrant notch leaves no intersection.</summary>
    [Test]
    [Arguments(0.5, 3.5, 1d, 2d)]
    [Arguments(2d, 5d, 2.5, 1d)]
    public async Task Should_return_an_empty_intersection_beside_the_pocket_or_notch(double cutBottom, double cutTop,
        double blockBottom, double blockHeight)
    {
        foreach (var storeEntityZones in new[] { true, false })
        {
            var (stock, crossing) = CreatePocketOperands(cutBottom, cutTop, blockBottom, blockHeight, storeEntityZones);
            await AssertEmpty(Brep.Boolean(stock, crossing, BrepBooleanOperation.Intersection));
        }
    }

    /// <summary>Verifies that the same exit retains one valid solid in union and difference.</summary>
    [Test]
    [Arguments(0.5, 3.5, 1d, 2d, BrepBooleanOperation.Union)]
    [Arguments(0.5, 3.5, 1d, 2d, BrepBooleanOperation.Difference)]
    [Arguments(2d, 5d, 2.5, 1d, BrepBooleanOperation.Union)]
    [Arguments(2d, 5d, 2.5, 1d, BrepBooleanOperation.Difference)]
    public async Task Should_keep_one_solid_when_combining_stock_with_a_pocket_or_notch(double cutBottom, double cutTop,
        double blockBottom, double blockHeight, BrepBooleanOperation operation)
    {
        var (stock, crossing) = CreatePocketOperands(cutBottom, cutTop, blockBottom, blockHeight);
        var pocketVolume = Math.Min(cutTop, Side) - cutBottom;
        var expected = 12 * Side * Side - pocketVolume - OverlapVolume(PocketOffset, blockHeight);
        if (operation == BrepBooleanOperation.Union)
            expected += Side * Side * blockHeight;

        var result = Brep.Boolean(stock, crossing, operation);

        await AssertOneSolid(result, expected);
    }

    /// <summary>Verifies the manifold narrow-strip union and its ordered face areas against SolidCore's measurements.</summary>
    [Test]
    [Arguments(1e-5, 127.99999999996022, 15.999199990099072, 15.999199999999998, 15.999970148884294, 32.000007937451336)]
    [Arguments(5e-6, 127.99999999999002, 15.999599995049532, 15.9996, 15.999985074442126, 32.00000396885098)]
    [Arguments(2e-6, 127.99999999999842, 15.999839998019816, 15.99984, 15.999994029776857, 32.00000158757047)]
    public async Task Should_join_the_narrow_strip_as_one_valid_solid(double offset, double volume,
        double firstRetainedSide, double secondRetainedSide, double crossingSide, double capArea)
    {
        double[] expectedAreas = [firstRetainedSide, secondRetainedSide, crossingSide, 16, 16, 16, 16, 16, capArea, capArea];
        foreach (var storeEntityZones in new[] { true, false })
        {
            var (first, second) = CreateStripOperands(offset, storeEntityZones);
            var union = Brep.Boolean(first, second, BrepBooleanOperation.Union);
            await AssertOneSolid(union, volume);
            await Assert.That((union.Faces.Length, union.Edges.Length, union.Vertices.Length)).IsEqualTo((10, 24, 16));
            await AssertNoCollapsedEdges(union);
            var actualAreas = Enumerable.Range(0, union.Faces.Length)
                .Select(index => union.GetFaceArea(new(index), RelativeAccuracy)).Order().ToArray();
            for (var i = 0; i < expectedAreas.Length; i++)
            {
                var allowance = i < expectedAreas.Length - 2 ? expectedAreas[i] * RelativeAccuracy : CapAreaAllowance;
                await Assert.That(actualAreas[i]).IsEqualTo(expectedAreas[i]).Within(allowance).Because($"sorted face area {i}");
            }
        }
    }

    /// <summary>Verifies that the narrow strip has an empty intersection and leaves the first box in the difference.</summary>
    [Test]
    [Arguments(1e-5)]
    [Arguments(5e-6)]
    [Arguments(2e-6)]
    public async Task Should_discard_the_thin_wedge_from_the_narrow_boxes(double offset)
    {
        var (first, second) = CreateStripOperands(offset);

        await AssertEmptyIntersectionAndUncutStock(first, second, Side * Side * Side);
    }

    /// <summary>Verifies that the two corner events remain distinct above the collapse threshold.</summary>
    [Test]
    [Arguments(9e-6)]
    [Arguments(7.4e-6)]
    [Arguments(3e-6)]
    [Arguments(1.5e-6)]
    [Arguments(1.2e-6)]
    public async Task Should_retain_one_solid_above_the_narrow_collapse_threshold(double offset)
    {
        var (first, second) = CreateStripOperands(offset);

        var union = Brep.Boolean(first, second, BrepBooleanOperation.Union);

        await AssertOneSolid(union, 2 * Side * Side * Side - OverlapVolume(offset, Side));
        await AssertNoCollapsedEdges(union);
    }

    /// <summary>Verifies the native refusal at the ambiguous narrow collapse boundary.</summary>
    [Test]
    [Arguments(BrepBooleanOperation.Union)]
    [Arguments(BrepBooleanOperation.Intersection)]
    [Arguments(BrepBooleanOperation.Difference)]
    public async Task Should_refuse_the_ambiguous_narrow_collapse_boundary(BrepBooleanOperation operation)
    {
        foreach (var storeEntityZones in new[] { true, false })
        {
            var (first, second) = CreateStripOperands(1e-6, storeEntityZones);
            Action apply = () => Brep.Boolean(first, second, operation);
            await Assert.That(apply).Throws<InvalidOperationException>();
        }
    }

    /// <summary>Verifies that the crossing at the wide exit retains one solid above its collapse threshold.</summary>
    [Test]
    [Arguments(1e-5)]
    [Arguments(9e-6)]
    [Arguments(7.45e-6)]
    [Arguments(7.4e-6)]
    [Arguments(5e-6)]
    [Arguments(3e-6)]
    [Arguments(2.5e-6)]
    public async Task Should_retain_one_solid_at_the_wide_exit(double offset)
    {
        var (first, second) = CreateStripOperands(offset, stockWidth: 12);

        var union = Brep.Boolean(first, second, BrepBooleanOperation.Union);

        await AssertOneSolid(union, (12 + Side) * Side * Side - OverlapVolume(offset, Side));
        await AssertNoCollapsedEdges(union);
        if (offset == PocketOffset)
            await Assert.That((union.Faces.Length, union.Edges.Length, union.Vertices.Length)).IsEqualTo((11, 27, 18));
        await AssertEmptyIntersectionAndUncutStock(first, second, 12 * Side * Side);
    }

    /// <summary>Verifies that the narrow-strip union becomes two valid touching regions below the collapse offset.</summary>
    [Test]
    [Arguments(4d, 8e-7)]
    [Arguments(4d, 5e-7)]
    [Arguments(12d, 1.5e-6)]
    [Arguments(12d, 1e-6)]
    [Arguments(12d, 5e-7)]
    public async Task Should_keep_two_touching_regions_below_the_strip_collapse_offset(double width, double offset)
    {
        var (first, second) = CreateStripOperands(offset, stockWidth: width);

        var union = Brep.Boolean(first, second, BrepBooleanOperation.Union);

        await Assert.That(union.GetMaterialCensus()).IsEqualTo((2, 0));
        var shared = Enumerable.Range(0, union.Edges.Length).Where(index => union.GetRadialEdgeUses(new(index)).Length == 4).ToArray();
        await Assert.That(shared.Length).IsEqualTo(1);
        var contact = union.GetEdge(new(shared[0]));
        var start = contact.Curve.Evaluate(contact.Interval.Min);
        var end = contact.Curve.Evaluate(contact.Interval.Max, SplineKnotSide.Left);
        await Assert.That(Math.Min(start.Z, end.Z)).IsEqualTo(0).Within(NativeZone);
        await Assert.That(Math.Max(start.Z, end.Z)).IsEqualTo(Side).Within(NativeZone);
        var nativeContact = new Point3d(2 - 2 * offset / Slope, 20 - offset, Side / 2);
        await Assert.That(start.Midpoint(end).OffsetFrom(nativeContact).Length).IsLessThanOrEqualTo(2 * NativeZone);
        await AssertNoCollapsedEdges(union);
        await AssertValid(union);
        var expected = (width + Side) * Side * Side - OverlapVolume(offset, Side);
        await Assert.That(union.GetVolume(RelativeAccuracy)).IsEqualTo(expected).Within(expected * RelativeAccuracy);
        await AssertEmptyIntersectionAndUncutStock(first, second, width * Side * Side);
    }

    /// <summary>Verifies that a deeper crossing retains its intersection material.</summary>
    [Test]
    public async Task Should_keep_a_crossing_outside_the_contact_band()
    {
        const double offset = 2e-3;
        var (first, second) = CreateStripOperands(offset);

        var intersection = Brep.Boolean(first, second, BrepBooleanOperation.Intersection);

        await AssertOneSolid(intersection, OverlapVolume(offset, Side));
    }

    private static (Brep Stock, Brep Crossing) CreatePocketOperands(double cutBottom, double cutTop, double blockBottom,
        double blockHeight, bool storeEntityZones = true)
    {
        var blank = CreateBox(new(-2, 16, 0), 12, Side, Side, storeEntityZones);
        var cutter = CreateBox(new(2, 19, cutBottom), 1, 2, cutTop - cutBottom, storeEntityZones);
        return (Brep.Boolean(blank, cutter, BrepBooleanOperation.Difference),
            CreateCrossingBox(PocketOffset, blockBottom, blockHeight, storeEntityZones));
    }

    private static (Brep First, Brep Second) CreateStripOperands(double offset, bool storeEntityZones = true, double stockWidth = Side) =>
        (CreateBox(new(-2, 16, 0), stockWidth, Side, Side, storeEntityZones), CreateCrossingBox(offset, 0, Side, storeEntityZones));

    private static Brep CreateCrossingBox(double offset, double bottom, double height, bool storeEntityZones = true)
    {
        var half = offset / Slope;
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, Side, Side, height)
            .Rotate(default, new(0, 0, 1), Math.Atan(Slope)).Translate(new((2 - half) - half, 20 - offset, bottom));
        return storeEntityZones ? WithNativeZones(body) : body;
    }

    private static Brep CreateBox(Vector3d origin, double length, double width, double height, bool storeEntityZones = true)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), length, width, height);
        return storeEntityZones ? WithNativeZones(body) : body;
    }

    private static Brep WithNativeZones(Brep body) =>
        new(body.Vertices.ToArray().Select(vertex => vertex with { Tolerance = NativeZone }).ToArray(),
            body.Edges.ToArray().Select(edge => edge with { Tolerance = NativeZone }).ToArray(),
            body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray(), NativeZone);

    private static double OverlapVolume(double offset, double height) =>
        0.5 * (offset / Slope + Slope * offset) * offset * height;

    private static async Task AssertEmptyIntersectionAndUncutStock(Brep first, Brep second, double volume)
    {
        await AssertEmpty(Brep.Boolean(first, second, BrepBooleanOperation.Intersection));
        var difference = Brep.Boolean(first, second, BrepBooleanOperation.Difference);
        await Assert.That((difference.Faces.Length, difference.Edges.Length, difference.Vertices.Length)).IsEqualTo((6, 12, 8));
        await AssertOneSolid(difference, volume);
    }

    private static async Task AssertEmpty(Brep body)
    {
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((0, 0, 0));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((0, 0));
        await AssertValid(body);
    }

    private static async Task AssertOneSolid(Brep body, double volume)
    {
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await AssertValid(body);
        await Assert.That(body.GetVolume(RelativeAccuracy)).IsEqualTo(volume).Within(volume * RelativeAccuracy);
    }

    private static async Task AssertValid(Brep body)
    {
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
    }

    private static async Task AssertNoCollapsedEdges(Brep body)
    {
        var hasCollapsedEdge = body.Edges.ToArray().Any(edge => edge.StartVertex.HasValue && edge.StartVertex == edge.EndVertex &&
            edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)).Length > 1e-9);
        await Assert.That(hasCollapsedEdge).IsFalse();
    }
}
