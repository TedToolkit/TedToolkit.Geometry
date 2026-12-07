using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSegmentClearanceTests
{
    private static readonly ProfileLineRecord Stroke = new(default, new(10, 0));
    private static readonly PlanarQuadrilateralRecord Box = new(new(7, -1), new(8, -1), new(8, 1), new(7, 1));

    [Test]
    [Arguments("merged")]
    [Arguments("reversed")]
    [Arguments("overlap")]
    [Arguments("covered")]
    [Arguments("unobstructed")]
    [Arguments("zero-margin-crossing")]
    public async Task Should_match_native_segment_complements_and_original_distances(string name)
    {
        var native = await ReadNative();
        var stroke = name == "reversed" ? new ProfileLineRecord(Stroke.End, Stroke.Start) : Stroke;
        ProfileLineRecord[] lines = name switch
        {
            "merged" => [Crossing(4), Crossing(5)],
            "reversed" => [Crossing(5), Crossing(4)],
            "overlap" => [new(new(4, 0), new(2, 0)), new(new(6, 0), new(9, 0))],
            "covered" => [Stroke],
            "unobstructed" => [new(new(4, 1), new(6, 1))],
            _ => [Crossing(4)],
        };
        PlanarQuadrilateralRecord[] boxes = name switch
        {
            "merged" => [Box],
            "reversed" => [new(Box.D, Box.C, Box.B, Box.A)],
            "unobstructed" => [new(new(3, 1), new(5, 1), new(5, 3), new(3, 3))],
            _ => [],
        };
        var margin = name switch { "overlap" => 1, "zero-margin-crossing" => 0, _ => .5 };
        await Assert.That(PlanarSegmentClearanceOperations.TryCut(stroke, lines, boxes, margin, out var pieces)).IsTrue();
        await SplineSpaceTests.Match([pieces.Length, .. pieces.SelectMany(piece =>
            new double[] { piece.Segment.Start.X, piece.Segment.Start.Y, piece.Segment.End.X, piece.Segment.End.Y, piece.Distance })],
            native[name], name);

        var from = 0d;
        foreach (var piece in pieces)
        {
            var measured = Math.Abs(piece.Segment.Start.X - stroke.Start.X);
            await Assert.That(Math.Abs(measured - piece.Distance)).IsLessThan(1e-12);
            await Assert.That(piece.Distance + 1e-12).IsGreaterThanOrEqualTo(from);
            from = piece.Distance + PlanarSegmentClearanceOperations.GetLength(piece.Segment);
        }
        await Assert.That(from).IsLessThanOrEqualTo(10 + 1e-12);
    }

    [Test]
    [Arguments("small", 1e-5)]
    [Arguments("unit", 1d)]
    [Arguments("large", 1e4)]
    public async Task Should_match_native_crossings_and_convex_clearance_at_three_scales(string name, double scale)
    {
        var native = await ReadNative();
        var half = .5 * scale;
        var box = new PlanarQuadrilateral2d(new(.4 * scale, -.1 * scale), new(.6 * scale, -.1 * scale),
            new(.6 * scale, .1 * scale), new(.4 * scale, .1 * scale));
        await Assert.That(PlanarSegmentClearance.TryCut(new(default, new(scale, 0)), [new(new(half, -half), new(half, half))],
            [box], .1 * scale, out var pieces)).IsTrue();
        await SplineSpaceTests.Match([pieces.Length, .. pieces.SelectMany(piece =>
            new double[] { piece.Segment.Start.X, piece.Segment.Start.Y, piece.Segment.End.X, piece.Segment.End.Y, piece.Distance })],
            native[name], name);
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(Math.Abs(pieces[0].Segment.Length / scale - .3)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(pieces[1].Segment.Length / scale - .3)).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_match_native_center_cross_extension_and_distinct_projected_ends()
    {
        var native = await ReadNative();
        await Assert.That(PlanarSegmentClearanceOperations.TryCreateCenterCross(new(10, 20), 3, 2, out var cross)).IsTrue();
        await SplineSpaceTests.Match([.. Values(cross.Horizontal), .. Values(cross.Vertical),
            PlanarSegmentClearanceOperations.GetLength(cross.Horizontal),
            Flag(!PlanarSegmentClearanceOperations.TryCreateCenterCross(new(1e5, 0), 3, 2, out _))],
            native["center-cross"], "center cross");
        await Assert.That(PlanarSegmentClearanceOperations.TryExtend(new(new(1, 1), new(4, 5)), 2.5, out var extended)).IsTrue();
        await Assert.That(PlanarSegmentClearanceOperations.TryExtend(new(default, new(2e5, 0)), 0, out var longSegment)).IsTrue();
        await SplineSpaceTests.Match([.. Values(extended!), .. Values(longSegment!)], native["extension"], "extension");

        var plane = new FrameRecord(new(10, 0, 0), new(1, 0, 0), new(0, 1, 0));
        await SplineSpaceTests.Match([
            Flag(PlanarSegmentClearanceOperations.HasDistinctProjectedEndpoints(plane, new(11, 2, 3), new(11, 2, 9))),
            Flag(PlanarSegmentClearanceOperations.HasDistinctProjectedEndpoints(plane, new(11, 2, 3), new(12, 2, 9))),
        ], native["projection"], "distinct projection");
    }

    [Test]
    public async Task Should_refuse_malformed_obstacles_and_out_of_range_inputs_like_native()
    {
        var native = await ReadNative();
        var crossed = new PlanarQuadrilateralRecord(default, new(1, 1), new(0, 1), new(1, 0));
        var tooMany = new ProfileLineRecord[100_001];
        Array.Fill(tooMany, Crossing(2));
        await SplineSpaceTests.Match([
            Flag(!PlanarSegmentClearanceOperations.TryCut(Stroke, [], [crossed], .5, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryCut(new(new(double.MaxValue, 0), Stroke.End), [], [], .5, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryCut(Stroke, [], [], double.NaN, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryCut(Stroke, [], [], 5001, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryCut(Stroke, [new(default, default)], [], .5, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryCut(Stroke, tooMany, [], .5, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryExtend(new(Stroke.End, Stroke.End), 1, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryExtend(Stroke, double.NaN, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryExtend(Stroke, 5001, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryExtend(new(new(0, double.PositiveInfinity), Stroke.End), 1, out _)),
            Flag(!PlanarSegmentClearanceOperations.TryExtend(new(new(-double.MaxValue, 0), new(double.MaxValue, 0)), 0, out _)),
        ], native["refusals"], "invalid input");
    }

    private static ProfileLineRecord Crossing(double x) => new(new(x, -2), new(x, 2));
    private static double[] Values(ProfileLineRecord segment) => [segment.Start.X, segment.Start.Y, segment.End.X, segment.End.Y];
    private static double Flag(bool value) => value ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("planar_segment_clearance", "TEDTOOLKIT_PLANAR_SEGMENT_CLEARANCE_REFERENCE");
}
