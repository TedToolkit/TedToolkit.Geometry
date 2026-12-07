using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MemberTrimGeometryTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly FrameRecord Xy = new(default, X, Y);
    private static readonly FrameRecord MainSection = new(default, Z, new(0, -1, 0));
    private static readonly double M = Math.Sqrt(.5);
    private static readonly StraightMemberRecord Main = Stock(MainSection, default, new(20, 0, 0), new(-2, -3), new(4, 1));

    [Test]
    public async Task Should_match_native_member_layout_roundtrip_and_axis_crossings()
    {
        var native = await ReadNative();
        var serialized = JsonSerializer.Serialize(Main);
        var parsed = JsonSerializer.Deserialize<StraightMemberRecord>(serialized);
        var keepsData = MemberTrimConverter.TryToKernel(parsed, out var member) && MemberTrimConverter.ToRecord(member) == Main;
        await SplineSpaceTests.Match([.. Values(Main.Section.Origin), .. Values(Main.Section.XAxis), .. Values(Main.Section.YAxis),
            .. Values(Main.Direction), Main.Length, Main.Min.X, Main.Min.Y, Main.Max.X, Main.Max.Y, Flag(keepsData)],
            native["member-data"], "straight member geometry");
        await Assert.That(MemberTrimOperations.GetAxis(Main, new(Slant(3, true), Slant(4, false)), out var adjusted)).IsEqualTo(MemberTrimError.None);
        await Assert.That(MemberTrimOperations.GetAxis(Main, default, out var original)).IsEqualTo(MemberTrimError.None);
        await SplineSpaceTests.Match([.. Axis(adjusted), .. Axis(original)], native["member-axis"], "member centerline crossings");
        await Assert.That(adjusted.Center).IsEqualTo(new Coordinate3(0, 1, 1));
    }

    [Test]
    public async Task Should_match_native_overlapping_projection_ranges_at_slanted_ends()
    {
        var native = await ReadNative();
        var startPlane = Slant(3, true);
        var endPlane = Slant(4, false);
        await Assert.That(MemberTrimOperations.GetExtent(Main, new(startPlane, endPlane), out var slanted))
            .IsEqualTo(MemberTrimError.None);
        await Assert.That(MemberTrimOperations.GetExtent(Main, default, out var square)).IsEqualTo(MemberTrimError.None);
        await SplineSpaceTests.Match([.. Extent(slanted), .. Extent(square)], native["member-extent"], "material extrusion range");
        foreach (var y in new[] { -1d, 3d })
        {
            var start = Crossing(startPlane, y);
            var end = Crossing(endPlane, y);
            await Assert.That(slanted.From).IsLessThan(start);
            await Assert.That(slanted.To).IsGreaterThan(end);
            await Assert.That(end - start).IsEqualTo(1);
        }
        await Assert.That(Crossing(startPlane, 3)).IsGreaterThan(Crossing(endPlane, -1));

        static double Crossing(FrameRecord plane, double y)
        {
            var normal = Vector(plane.XAxis).Cross(Vector(plane.YAxis));
            return plane.Origin.X - normal.Y * y / normal.X;
        }
    }

    [Test]
    public async Task Should_match_native_inward_cut_parallel_cut_crossing_and_excess_reach_refusals()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([
            MemberTrimConverter.TryToKernel(Main with { Direction = new(2, 0, 0) }, out _) ? 0 : (double)MemberTrimError.Degenerate,
            (double)MemberTrimOperations.GetAxis(Main, new(null, Xy), out _),
            (double)MemberTrimOperations.GetExtent(Main, new(Square(4), null), out _),
            (double)MemberTrimOperations.GetExtent(Main, new(null, Square(1_000_001)), out _),
            (double)MemberTrimOperations.GetExtent(Main, new(Slant(5, true), Slant(4, false)), out _),
            (double)MemberTrimOperations.GetExtent(Main, new(Slant(3, true), Slant(4, true)), out _),
            (double)MemberTrimOperations.GetExtent(Main,
                new(null, Slant(4, false) with { Origin = new(double.MaxValue, -double.MaxValue, 0) }), out _),
        ], native["member-refusals"], "member end refusals");
        await Assert.That(MemberTrimOperations.GetExtent(Main, new(Square(4), null), out var failed)).IsEqualTo(MemberTrimError.WrongWay);
        await Assert.That(failed).IsEqualTo(default(MemberTrimExtentRecord));
    }

    [Test]
    [Arguments("dual-targets", MemberEndRecord.Nearer, .5)]
    [Arguments("plane-target", MemberEndRecord.End, .25)]
    [Arguments("butt-nearer", MemberEndRecord.Nearer, .5)]
    [Arguments("butt-far", MemberEndRecord.End, .5)]
    [Arguments("butt-away", MemberEndRecord.Start, .5)]
    [Arguments("butt-miss", MemberEndRecord.Nearer, .5)]
    [Arguments("same-end", MemberEndRecord.Nearer, 0d)]
    [Arguments("parallel-line", MemberEndRecord.Nearer, 0d)]
    [Arguments("invalid-line", MemberEndRecord.Nearer, 0d)]
    [Arguments("plane-miss", MemberEndRecord.Nearer, 0d)]
    public async Task Should_match_native_target_selection_butt_sides_or_competing_ends(string key, MemberEndRecord end, double gap)
    {
        var native = await ReadNative();
        var other = Other(0);
        MemberTrimTargetRecord[] targets = key switch
        {
            "dual-targets" => [new MemberTrimTargetRecord.Point(new(2, 0, 0)), new MemberTrimTargetRecord.Line(new(19, 0, 0), new(1, 1, 0))],
            "plane-target" => [new MemberTrimTargetRecord.Plane(Square(22))],
            "butt-nearer" => [new MemberTrimTargetRecord.Member(other, default)],
            "butt-far" or "butt-away" => [new MemberTrimTargetRecord.Member(other, default, MemberSideRecord.Left)],
            "butt-miss" => [new MemberTrimTargetRecord.Member(Other(20), default)],
            "same-end" => [new MemberTrimTargetRecord.Plane(Xy), new MemberTrimTargetRecord.Point(new(2, 0, 0)),
                new MemberTrimTargetRecord.Point(new(3, 0, 0))],
            "parallel-line" => [new MemberTrimTargetRecord.Line(new(3, 0, 0), new(2, 0, 0))],
            "invalid-line" => [new MemberTrimTargetRecord.Line(new(3, 0, 0), default)],
            _ => [new MemberTrimTargetRecord.Plane(Xy)],
        };
        var portable = JsonSerializer.Deserialize<MemberTrimTargetRecord[]>(JsonSerializer.Serialize(targets))!;
        var result = MemberTrimOperations.Trim(Main, default, end, portable, gap, out var cuts);
        var row = result.Status switch
        {
            MemberTrimStatus.Success => new double[] { 0 }.Concat(Cut(cuts.Start)).Concat(Cut(cuts.End)).ToArray(),
            MemberTrimStatus.Geometry => [1, (double)result.Error, result.TargetIndex ?? -1],
            MemberTrimStatus.SameEnd => [2, result.TargetIndex ?? -1, result.ConflictingTargetIndex ?? -1, result.End == MemberEndRecord.Start ? 0 : 1],
            _ => [3],
        };
        await SplineSpaceTests.Match(row, native[key], key);
        if (!result.Succeeded)
        {
            await Assert.That(cuts).IsEqualTo(default(MemberTrimCutsRecord));
            return;
        }
        if (cuts.Start is { } start)
            await Assert.That(start.Normal.X).IsLessThan(0);
        if (cuts.End is { } finish)
            await Assert.That(finish.Normal.X).IsGreaterThan(0);
        if (key == "dual-targets")
        {
            var cut = cuts.End!.Value;
            var measure = Vector(cut.Normal).Dot(Vector(cut.Origin).Subtract(new(19, 0, 0)));
            await Assert.That(Math.Abs(measure + gap)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(Vector(cut.Normal).Dot(new(1, 1, 0)))).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_match_native_run_on_offsets_and_coping_witnesses()
    {
        var native = await ReadNative();
        var which = MemberEndRecord.Nearer;
        var inside = new Coordinate2(.5, -.25);
        await Assert.That(MemberTrimOperations.GetRunOn(Main, default, which, new(-4, -2, -2), new(3, 2, 3), inside, out var start))
            .IsEqualTo(MemberTrimError.None);
        await Assert.That(MemberTrimOperations.GetRunOn(Main, default, which, new(22, -2, -2), new(30, 2, 3), inside, out var end))
            .IsEqualTo(MemberTrimError.None);
        await SplineSpaceTests.Match([.. RunOn(start), .. RunOn(end)], native["run-on"], "coping extension and witnesses");
        await Assert.That(start.Past.X).IsLessThan(-4);
        await Assert.That(end.Past.X).IsGreaterThan(30);
        await Assert.That(start.Keep.X).IsGreaterThan(0);
        await Assert.That(end.Keep.X).IsLessThan(20);
        await Assert.That(start.Keep.Y).IsEqualTo(.25);
        await Assert.That(start.Keep.Z).IsEqualTo(.5);
    }

    [Test]
    public async Task Should_match_native_gap_moves_and_corner_offsets()
    {
        var native = await ReadNative();
        var moves = MemberTrimOperations.GetGapMoves([X, Y, X, new(-1, 0, 0), new(double.NaN, 0, 0), new(-.5, 0, Math.Sqrt(.75))], 2);
        await SplineSpaceTests.Match(moves.SelectMany(Values).ToArray(), native["gap-moves"], "coping gap moves");
        await Assert.That(moves.Contains(new(2, 2, 0))).IsTrue();
        await Assert.That(moves.Contains(default)).IsFalse();
    }

    private static StraightMemberRecord Other(double height)
    {
        var start = new Coordinate3(10, -15, height);
        return Stock(new(start, X, new(0, 0, -1)), start, new(10, 15, height), new(-2, -3), new(2, 3));
    }

    private static StraightMemberRecord Stock(FrameRecord frame, Coordinate3 start, Coordinate3 end, Coordinate2 min, Coordinate2 max) =>
        MemberTrimOperations.Create(frame, start, end, min, max, out var stock) == MemberTrimError.None
            ? stock : throw new InvalidOperationException("Expected valid straight stock.");

    private static FrameRecord Square(double x) => new(new(x, 0, 0), Y, Z);
    private static FrameRecord Slant(double x, bool start) => new(new(x, 0, 0), Z, start ? new(M, M, 0) : new(-M, -M, 0));
    private static double[] Axis(MemberTrimAxisRecord axis) => [.. Values(axis.Center), axis.Start, axis.End, axis.Length];
    private static double[] Extent(MemberTrimExtentRecord extent) => [extent.From, extent.To, Flag(extent.CutStart), Flag(extent.CutEnd)];
    private static double[] Cut(MemberCutPlaneRecord? cut) => cut is { } value ? [1, .. Values(value.Origin), .. Values(value.Normal)] : [0];
    private static double[] RunOn(MemberRunOnRecord result) => [result.End == MemberEndRecord.Start ? 0 : 1,
        .. Values(result.Cut.Origin), .. Values(result.Cut.Normal), .. Values(result.Keep), .. Values(result.Past)];
    private static Vector3d Vector(Coordinate3 value) => new(value.X, value.Y, value.Z);
    private static double[] Values(Coordinate3 value) => [value.X, value.Y, value.Z];
    private static double Flag(bool value) => value ? 1 : 0;
    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("member_trim", "TEDTOOLKIT_MEMBER_TRIM_REFERENCE");
}
