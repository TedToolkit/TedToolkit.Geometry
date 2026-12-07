using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MemberPathTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly Coordinate3 NegativeY = new(0, -1, 0);
    private static readonly FrameRecord Placed = new(new(3, -2, 4), X, new(0, 0, -1));

    [Test]
    public async Task Should_match_native_placed_line_arc_and_directed_retained_intervals()
    {
        var native = await ReadNative();
        await Assert.That(MemberPathOperations.TryCreatePlanar(Placed, new ProfileLineRecord(new(-2, 4), new(3, -3)), out var line)).IsTrue();
        await Assert.That(MemberPathOperations.TryCreatePlanar(Placed, new ProfileArcRecord(new(1, 2), 2.5, .4, -1.2), out var planarArc)).IsTrue();
        await Assert.That(MemberPathOperations.TryCreateRetainedLine(new(new(2, 4, 6), new(4, 3, 8)), new(1.5, -.5), out var retained)).IsTrue();
        var major = Arc(new(3, 0, 0), new(0, 3, 0), default, new(0, 0, -1), 3);
        await SplineSpaceTests.Match([.. PieceValues(line), .. PieceValues(planarArc), .. PieceValues(retained), .. PieceValues(major)],
            native["defined-pieces"], "member path piece construction");
        await Assert.That(retained.Start).IsEqualTo(new Coordinate3(5, 2.5, 9));
        await Assert.That(((MemberPathSegmentRecord.Arc)major.Segment).AngleRadians).IsGreaterThan(Math.PI);
        await Assert.That(MemberPathOperations.TryGetLineLength(planarArc, out var arcLength)).IsTrue();
        await Assert.That(arcLength).IsNull();
    }

    [Test]
    public async Task Should_match_native_compound_orientation_and_validate_each_record_roundtrip()
    {
        var native = await ReadNative();
        var path = Compound();
        path[0] = Line(path[0].End, path[0].Start);
        path[2] = Arc(path[2].End, path[2].Start, new(0, 100, 100), NegativeY, 100);
        var original = path.ToArray();
        await Assert.That(MemberPathOperations.Orient(path, out var oriented).Succeeded).IsTrue();
        await SplineSpaceTests.Match(oriented.SelectMany(PieceValues).ToArray(), native["oriented-compound"], "oriented compound");
        var roundTrip = new double[oriented.Length];
        for (var i = 0; i < oriented.Length; i++)
        {
            var record = oriented[i];
            var json = JsonSerializer.Serialize(record);
            var read = JsonSerializer.Deserialize<MemberPathPieceRecord>(json);
            roundTrip[i] = Flag(MemberPathConverter.TryToKernel(read, out var piece) && MemberPathConverter.ToRecord(piece) == record);
        }
        await SplineSpaceTests.Match(roundTrip, native["piece-roundtrip"], "member path records");
        await Assert.That(path.SequenceEqual(original)).IsTrue();
        var segments = oriented.Select(piece => ReadPiece(piece).Segment).ToArray();
        await Assert.That(SweepPathQueries.CheckSegmentJoins(segments).Verdict).IsEqualTo(ToleranceVerdict.Yes);
    }

    [Test]
    public async Task Should_match_native_absolute_arc_gap_coordinate_limits_and_wrong_authored_parts()
    {
        var native = await ReadNative();
        var path = Compound();
        var arc = (MemberPathSegmentRecord.Arc)path[1].Segment;
        await SplineSpaceTests.Match([
            .. Issue(MemberPathOperations.TryCreateLine(default, new(1e-6, 0, 0), out _), MemberPathError.Line),
            .. Issue(MemberPathOperations.TryCreateLine(default, new(1.00000001e9, 0, 0), out _), MemberPathError.Line),
            .. Issue(MemberPathOperations.TryCreateSpatialArc(X, Y, default, Z, double.NaN, out _), MemberPathError.Arc),
            .. Issue(MemberPathOperations.TryCreateSpatialArc(X, Y, default, new(0, 0, 2), 1, out _), MemberPathError.Arc),
            .. Issue(MemberPathOperations.TryCreateSpatialArc(new(1e6, 0, 0), new(0, 1e6 + .5, 0), default, Z, 1e6, out _), MemberPathError.Arc),
            .. Issue(MemberPathOperations.TryCreateSpatialArc(new(1e6, 0, 0), new(.5, 1e6, 0), default, Z, 1e6, out _), MemberPathError.Arc),
            .. Issue(MemberPathOperations.TryCreateRetainedLine(new(default, X), new(0, double.PositiveInfinity), out _), MemberPathError.Line),
            .. Issue(MemberPathConverter.TryToKernel(path[1] with { Start = new(0, 0, 5) }, out _), MemberPathError.Arc),
            .. Issue(MemberPathConverter.TryToKernel(path[0] with { StartTangent = new(0, 1 - 5e-10, 0) }, out _), MemberPathError.Line),
            .. Issue(MemberPathConverter.TryToKernel(path[1] with { Segment = arc with { Axis = new(0, 0, 2) } }, out _), MemberPathError.Arc),
        ], native["piece-refusals"], "invalid piece data");
    }

    [Test]
    public async Task Should_match_native_connection_tangency_closed_path_and_count_refusals()
    {
        var native = await ReadNative();
        var path = Compound();
        (path[1], path[2]) = (path[2], path[1]);
        var original = path.ToArray();
        MemberPathPieceRecord[] corner = [Line(default, X), Line(X, new(1, 1, 0))];
        Coordinate3[] orbit = [X, Y, new(-1, 0, 0), NegativeY];
        var closed = orbit.Select((start, i) => Arc(start, orbit[(i + 1) % orbit.Length], default, Z, 1)).ToArray();
        await SplineSpaceTests.Match([
            .. Issue(MemberPathOperations.Orient(path, out var refused)),
            .. Issue(MemberPathOperations.Orient(corner, out _)),
            .. Issue(MemberPathOperations.Orient(closed, out _)),
            .. Issue(MemberPathOperations.Orient([], out _)),
            .. Issue(MemberPathOperations.Orient(Enumerable.Repeat(path[0], 1001).ToArray(), out _)),
        ], native["path-refusals"], "stock path refusals");
        await Assert.That(path.SequenceEqual(original)).IsTrue();
        await Assert.That(refused.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_match_native_world_up_vertical_limit_and_section_turn()
    {
        var native = await ReadNative();
        (Coordinate3 Direction, double Turn)[] seeds = [(new(0, 2, 0), 0), (new(1e-8, 0, 1), .4),
            (new(1e-5, 0, 1), -.4), (new(1, 2, 3), 1.7)];
        var result = new List<double>();
        foreach (var (direction, turn) in seeds)
        {
            await Assert.That(MemberPathOperations.TryGetAxes(direction, turn, out var axes)).IsTrue();
            result.AddRange([.. Values(axes.X), .. Values(axes.Y)]);
        }
        await SplineSpaceTests.Match(result.ToArray(), native["section-axes"], "stock frame axes");
        await SplineSpaceTests.Match([
            Flag(!MemberPathOperations.TryGetAxes(default, 0, out _)),
            Flag(!MemberPathOperations.TryGetAxes(Z, double.NaN, out _)),
        ], native["axis-refusals"], "stock frame axis refusals");
    }

    [Test]
    public async Task Should_match_native_transported_frames_and_recover_the_anchor_both_directions()
    {
        var native = await ReadNative();
        var path = Compound();
        var anchor = new Coordinate2(3, 7);
        await Assert.That(MemberPathOperations.GetTerminalPlanes(path, anchor, 0, out var sections).Succeeded).IsTrue();
        await Assert.That(MemberPathOperations.GetSectionPlane(path[0], new(2, -1), Math.PI / 4, out var turned).Succeeded).IsTrue();
        await SplineSpaceTests.Match([.. FrameValues(sections.Start), .. FrameValues(sections.End), .. FrameValues(turned)],
            native["terminal-planes"], "compound section transport");
        await CheckFrame(sections.Start, path[0].Start, path[0].StartTangent, anchor);
        await CheckFrame(sections.End, path[^1].End, path[^1].EndTangent, anchor);
        Array.Reverse(path);
        await Assert.That(MemberPathOperations.Orient(path, out var backward).Succeeded).IsTrue();
        await Assert.That(MemberPathOperations.GetTerminalPlanes(backward.AsSpan(), default, 0, out var reversed).Succeeded).IsTrue();
        await SplineSpaceTests.Match([.. FrameValues(reversed.Start), .. FrameValues(reversed.End)], native["reverse-terminal-planes"], "reversed frames");
        await CheckFrame(reversed.Start, backward[0].Start, backward[0].StartTangent, default);
        await CheckFrame(reversed.End, backward[^1].End, backward[^1].EndTangent, default);
        await SplineSpaceTests.Match([
            .. Issue(MemberPathOperations.GetTerminalPlanes([], default, 0, out _)),
            .. Issue(MemberPathOperations.GetTerminalPlanes(backward.AsSpan(), new(double.NaN, 0), 0, out _)),
            .. Issue(MemberPathOperations.GetSectionPlane(backward[0], default, double.PositiveInfinity, out _)),
        ], native["terminal-refusals"], "terminal frame refusals");
    }

    [Test]
    public async Task Should_match_native_profile_hulls_and_circular_bend_clearance()
    {
        var native = await ReadNative();
        var path = Compound();
        var mixed = new PlanarProfileRegionRecord(new([
            new ProfileConicRecord(new(-9, 0), new(-8, 4), new(0, 6), .55),
            new ProfileBezierRecord([new(0, 6), new(5, 7), new(14, 2), new(8, 0)]),
            new ProfileLineRecord(new(8, 0), new(-9, 0)),
        ]), []);
        var bad = new PlanarProfileRegionRecord(new([new ProfileConicRecord(default, new(1, 1), new(1, 0), 0)]), []);
        MemberPathResult Check(PlanarProfileRegionRecord region, Coordinate2 anchor = default, double turn = 0) =>
            MemberPathOperations.CheckBendClearance(path, region, anchor, turn);
        await SplineSpaceTests.Match([
            .. Issue(Check(Rectangle(10))),
            .. Issue(Check(Rectangle(101))),
            .. Issue(Check(Rectangle(10), new(-91, 0))),
            .. Issue(Check(mixed, turn: Math.PI / 4)),
            .. Issue(MemberPathOperations.CheckBendClearance(path.AsSpan(0, 1), bad, default, 0)),
            .. Issue(MemberPathOperations.CheckBendClearance(path.AsSpan(0, 1), new(new([]), []), default, 0)),
            .. Issue(Check(Rectangle(10), new(double.NaN, 0))),
        ], native["bend-clearance"], "bend-axis clearance");
        var round = new List<double>();
        foreach (var turn in new[] { 0d, Math.PI / 4, Math.PI / 2 })
            foreach (var radius in new[] { 80d, 100d, 99.9981 })
                round.AddRange(Issue(MemberPathOperations.CheckBendClearance(path.AsSpan(1, 1),
                    new(new([new ProfileArcRecord(default, radius, 0, Math.Tau)]), []), default, turn)));
        await SplineSpaceTests.Match(round.ToArray(), native["round-clearance"], "round section turn invariance");
    }

    private static async Task CheckFrame(FrameRecord frame, Coordinate3 endpoint, Coordinate3 tangent, Coordinate2 anchor)
    {
        var x = Vector(frame.XAxis);
        var y = Vector(frame.YAxis);
        var at = new Point3d(frame.Origin.X, frame.Origin.Y, frame.Origin.Z).Along(x, anchor.X).Along(y, anchor.Y);
        await Assert.That(at.OffsetFrom(new(endpoint.X, endpoint.Y, endpoint.Z)).Length).IsLessThan(1e-11);
        await Assert.That(x.Cross(y).Subtract(Vector(tangent)).Length).IsLessThan(1e-11);
    }

    private static PlanarProfileRegionRecord Rectangle(double halfWidth)
    {
        Coordinate2[] corners = [new(-halfWidth, -2), new(halfWidth, -2), new(halfWidth, 2), new(-halfWidth, 2)];
        return new(new([.. corners.Select((point, i) => new ProfileLineRecord(point, corners[(i + 1) % 4]))]), []);
    }

    private static MemberPathPieceRecord[] Compound() =>
    [
        Line(new(100, -200, 0), new(100, 0, 0)),
        Arc(new(100, 0, 0), new(0, 100, 0), default, Z, 100),
        Arc(new(0, 100, 0), new(-100, 100, 100), new(0, 100, 100), Y, 100),
        Line(new(-100, 100, 100), new(-100, 100, 300)),
    ];

    private static MemberPathPieceRecord Line(Coordinate3 a, Coordinate3 b) =>
        MemberPathOperations.TryCreateLine(a, b, out var piece) ? piece : throw new InvalidOperationException("Expected a stock line.");

    private static MemberPathPieceRecord Arc(Coordinate3 a, Coordinate3 b, Coordinate3 center, Coordinate3 normal, double radius) =>
        MemberPathOperations.TryCreateSpatialArc(a, b, center, normal, radius, out var piece)
            ? piece : throw new InvalidOperationException("Expected a stock arc.");

    private static MemberPathPiece3d ReadPiece(MemberPathPieceRecord piece) =>
        MemberPathConverter.TryToKernel(piece, out var result) ? result : throw new InvalidOperationException("Expected a valid stock piece.");

    private static double[] PieceValues(MemberPathPieceRecord piece)
    {
        if (!MemberPathOperations.TryGetLineLength(piece, out var length))
            throw new InvalidOperationException("The stock piece is invalid.");
        double[] segment = piece.Segment switch
        {
            MemberPathSegmentRecord.Line line => [0, .. Values(line.Start), .. Values(line.End), 0, 0, 0, 0],
            MemberPathSegmentRecord.Arc arc => [1, .. Values(arc.Start), .. Values(arc.Center), .. Values(arc.Axis), arc.AngleRadians],
            _ => throw new InvalidOperationException("Expected a stock segment."),
        };
        return [.. Values(piece.Start), .. Values(piece.End), .. Values(piece.StartTangent), .. Values(piece.EndTangent), length ?? -1, .. segment];
    }

    private static double[] Issue(bool success, MemberPathError failure) => Issue(new(success ? MemberPathError.None : failure));
    private static double[] Issue(MemberPathResult result) => [(double)result.Error, result.PieceIndex ?? -1];
    private static double[] FrameValues(FrameRecord frame) => [.. Values(frame.Origin), .. Values(frame.XAxis), .. Values(frame.YAxis)];
    private static Vector3d Vector(Coordinate3 coordinate) => new(coordinate.X, coordinate.Y, coordinate.Z);
    private static double[] Values(Coordinate3 coordinate) => [coordinate.X, coordinate.Y, coordinate.Z];
    private static double Flag(bool value) => value ? 1 : 0;
    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("member_paths", "TEDTOOLKIT_MEMBER_PATHS_REFERENCE");
}
