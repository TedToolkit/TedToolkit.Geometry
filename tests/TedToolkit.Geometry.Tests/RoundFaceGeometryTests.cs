using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundFaceGeometryTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly RoundFaceSeatRecord ShaftSeat = new(new(default, X, Y), 1, 30, new(10, 0, 15));
    private static readonly RoundFaceProbeResult Empty = new(RoundFaceProbeStatus.Empty);
    private const double MeasurementTolerance = 1e-5;

    [Test]
    public async Task Should_match_the_free_ends_tight_extent_and_whole_band()
    {
        var native = await ReadNative();
        var body = Record(Shaft());
        var seat = RoundTrip(ShaftSeat);
        var measured = RoundFaceOperations.GetExtent(body, seat);
        await SplineSpaceTests.Match([measured.Low, measured.High, measured.Across], native["shaft-extents"], "shaft extent");
        var far = RoundFaceOperations.GetFarEnd(seat);
        var firstEnd = RoundTrip(RoundFaceOperations.ReadPastEnd(body, seat, 10, false, 9));
        var farEnd = RoundFaceOperations.ReadPastEnd(body, far, 10, false, 9);
        await MatchEnd(firstEnd, native["shaft-free"], "free shaft end");
        await SplineSpaceTests.Match([far.Frame.Origin.Z, far.Inward, far.Room, far.ReferencePoint.Z],
            native["shaft-far"][..4], "far end placement");
        await MatchEnd(farEnd, native["shaft-far"][4..], "opposite shaft end");
        await SplineSpaceTests.Match([
            Flag(RoundFaceOperations.IsWholeBand(body, seat, 10)),
            Refusal(() => RoundFaceOperations.IsWholeBand(body, seat, 4)),
            RoundFaceOperations.StandsOver(body, seat, 10, 10, 30, 35),
        ], native["shaft-bands"], "band and empty overhang");
        await Assert.That(RoundFaceOperations.GetFarEnd(far)).IsEqualTo(seat);
    }

    [Test]
    [Arguments("chamfer")]
    [Arguments("neck")]
    [Arguments("collar")]
    [Arguments("long-taper")]
    public async Task Should_match_end_transitions_measured_on_exact_solid_bodies(string key)
    {
        var native = await ReadNative();
        var extension = key switch
        {
            "chamfer" => Cone(-1, 9, 10, 1),
            "neck" => Cylinder(-20, 6, 20),
            "collar" => Cylinder(-5, 15, 5),
            "long-taper" => Cone(-20, 8, 10, 20),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var body = Record(Brep.Boolean(Shaft(), extension, BrepBooleanOperation.Union));
        var radius = key is "chamfer" or "long-taper" ? 9.5 : 9;
        var end = RoundFaceOperations.ReadPastEnd(body, ShaftSeat, 10, false, radius);
        await MatchEnd(end, native[key], key);
    }

    [Test]
    public async Task Should_match_the_collar_extent_and_grow_blocks_in_each_orientation()
    {
        var native = await ReadNative();
        var body = Record(Brep.Boolean(Shaft(), Cylinder(-5, 15, 5), BrepBooleanOperation.Union));
        var far = RoundFaceOperations.GetFarEnd(ShaftSeat);
        var near = RoundFaceOperations.CreateGrowBlock(body, ShaftSeat, 10, 2, 0, .5);
        var opposite = RoundTrip(RoundFaceOperations.CreateGrowBlock(body, far, 10, -2, 1, .5));
        await SplineSpaceTests.Match([
            RoundFaceOperations.StandsOver(body, ShaftSeat, 10, 10, -5, 0),
            RoundFaceOperations.StandsOver(body, ShaftSeat, 10, 16, -5, 0),
            RoundFaceOperations.StandsOver(body, ShaftSeat, 10, 10, 6, 5),
            near.Radius, near.From, near.To, opposite.Radius, opposite.From, opposite.To, opposite.Frame.Origin.Z,
        ], native["collar-extent-and-block"], "cylindrical grow slabs");
    }

    [Test]
    public async Task Should_match_the_counterbore_and_both_sides_of_its_clear_ledge()
    {
        var native = await ReadNative();
        var sleeve = Brep.Boolean(Cylinder(-4, 20, 34), Cylinder(-10, 5, 50), BrepBooleanOperation.Difference);
        var body = Record(Brep.Boolean(sleeve, Cylinder(-10, 8, 10), BrepBooleanOperation.Difference));
        var seat = ShaftSeat with { ReferencePoint = new(5, 0, 15) };
        await MatchEnd(RoundFaceOperations.ReadPastEnd(body, seat, 5, true, 5.5), native["counterbore"], "counterbore");
        await SplineSpaceTests.Match([
            Flag(RoundFaceOperations.IsBesideClear(body, seat, 5, 6)),
            Flag(RoundFaceOperations.IsBesideClear(body, seat, 5, 9)),
            Flag(RoundFaceOperations.IsWholeBand(body, seat, 5)),
        ], native["counterbore-band"], "clear ledge and bore band");
    }

    [Test]
    public async Task Should_measure_a_rotated_seat_in_its_own_axes()
    {
        var native = await ReadNative();
        var placement = new Transform3d(new(8, 2, -5), new(.8, 0, .6), new(0, 1, 0), new(-.6, 0, .8));
        var body = Record(Shaft().Transform(placement));
        var seat = ShaftSeat with { Frame = new(new(8, 2, -5), new(.8, 0, .6), Y) };
        var extent = RoundFaceOperations.GetExtent(body, seat);
        await SplineSpaceTests.Match([extent.Low, extent.High, extent.Across,
            Flag(RoundFaceOperations.IsWholeBand(body, seat, 10))], native["rotated-seat"], "oblique seat");
        var inverse = RoundFaceGeometry.IntoSeat(RoundFaceConverter.ToKernel(seat));
        var point = new Point3d(1, -1, 3);
        await Assert.That(inverse.Transform(placement.Transform(point)).OffsetFrom(point).Length)
            .IsLessThanOrEqualTo(1e-12);
    }

    [Test]
    public async Task Should_match_the_distinction_between_bad_seats_bad_numbers_and_probe_failures()
    {
        var native = await ReadNative();
        var body = Record(Shaft());
        var bad = ShaftSeat with { Frame = ShaftSeat.Frame with { YAxis = X } };
        await SplineSpaceTests.Match([
            Refusal(() => RoundFaceOperations.GetExtent(body, bad)),
            Flag(RoundFaceOperations.ReadPastEnd(body, bad, 10, false, 9).Open),
            Refusal(() => RoundFaceOperations.StandsOver(body, ShaftSeat, double.NaN, 10, 0, 3)),
            Refusal(() => RoundFaceOperations.IsBesideClear(body, ShaftSeat, 10, 0)),
            Refusal(() => RoundFaceOperations.CreateGrowBlock(body, ShaftSeat, 10, double.PositiveInfinity, 0, 0)),
        ], native["body-refusals"], "invalid numeric and seat input");

        var seat = RoundFaceConverter.ToKernel(ShaftSeat);
        var extent = new RoundFaceExtent(-1, 30, 10);
        await SplineSpaceTests.Match([
            Refusal(() => RoundFaceGeometry.StandsOver(seat, 10, extent, 3, 0, 1, _ => default)),
            RoundFaceGeometry.StandsOver(seat, 10, extent, 10, 0, 1, _ => throw new InvalidOperationException("Unexpected probe.")),
            Refusal(() => RoundFaceGeometry.IsBesideClear(seat, 10, 9, _ => default)),
        ], native["unread-queries"], "unread probes");
    }

    [Test]
    [Arguments("unread-first")]
    [Arguments("unread-depth")]
    [Arguments("scripted-chamfer")]
    [Arguments("scripted-bore")]
    public async Task Should_match_bounded_probe_parameters_read_order_and_transition(string key)
    {
        var native = await ReadNative();
        var seat = RoundFaceConverter.ToKernel(ShaftSeat);
        RoundFaceProbeResult[] plan = key switch
        {
            "unread-first" => [default],
            "unread-depth" => [Empty, default, default],
            "scripted-chamfer" => [Empty, Piece(10, -.500011, -.001), Piece(9.999989, -.011, -.000011),
                Piece(9.011, -1, -.989), Piece(9.5, -.511, -.5), Piece(9.9, -.111, -.1)],
            "scripted-bore" => [Empty, Piece(5.5, -.5, -.001), Piece(5.06, -.0625, -.001),
                Piece(5.5, -.5, -.001), Piece(5.9, -.9, -.001)],
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var bore = key == "scripted-bore";
        var probes = new List<RoundFaceProbe>();
        var end = RoundFaceGeometry.ReadPastEnd(seat, bore ? 5 : 10, bore, bore ? 5.5 : key == "scripted-chamfer" ? 9.5 : 9,
            new RoundFaceExtent(-1, 30, bore ? 20 : 10), probe =>
            {
                var index = probes.Count;
                probes.Add(probe);
                return index < plan.Length ? plan[index] : default;
            });
        await SplineSpaceTests.Match([.. EndValues(RoundFaceConverter.ToRecord(end)), probes.Count,
            .. probes.SelectMany(p => new[] { p.InnerRadius ?? 0, p.OuterRadius, p.From, p.To })],
            native[key], key);
        await Assert.That(probes.Count).IsLessThanOrEqualTo(RoundFaceGeometry.MaximumEndProbes);
    }

    [Test]
    public async Task Should_match_sampled_rims_seams_and_interruptions()
    {
        var native = await ReadNative();
        var seat = RoundFaceConverter.ToKernel(ShaftSeat);
        var cylinder = new RoundFaceSupport(default, new(1, 0, 0), new(0, 1, 0), 10);
        var a = new Point3d(10, 0, 0);
        var b = new Point3d(10, 0, 30);
        ImmutableArray<Point3d> samples = [.. Enumerable.Range(1, 23).Select(i =>
        {
            var (s, c) = Math.SinCos(Math.Tau * i / 24);
            return new Point3d(10 * c, 10 * s, 0);
        })];
        var sampled = new RoundFaceBandEdge(null, false, (a, a), samples);
        var seam = new RoundFaceBandEdge(null, true, (a, b));
        var bore = new RoundFaceBandEdge(new(new(10, 0, 15), new(0, 1, 0), new(0, 0, 1), 2), false, null);
        var curvedSeam = new RoundFaceBandEdge(null, false, (a, b), [new(9, 1, 15)]);
        RoundFaceBand Band(params RoundFaceBandEdge[] edges) => new(cylinder, [.. edges]);
        await SplineSpaceTests.Match([
            Flag(RoundFaceGeometry.IsWholeBand(seat, 10, [Band(sampled, seam)])),
            Flag(RoundFaceGeometry.IsWholeBand(seat, 10, [Band(seam, bore)])),
            Flag(RoundFaceGeometry.IsWholeBand(seat, 10, [Band(sampled, curvedSeam)])),
            Flag(RoundFaceGeometry.IsWholeBand(seat, 10, [Band(default(RoundFaceBandEdge))])),
            Refusal(() => RoundFaceGeometry.IsWholeBand(seat, 12, [Band(seam)])),
        ], native["classified-bands"], "whole band classification");
    }

    [Test]
    public async Task Should_use_the_axial_path_only_for_roundoff_aligned_bands()
    {
        var coaxial = Shaft().ReadRoundFaceMeridian(default);
        var eccentric = Shaft().Transform(Transform3d.CreateTranslation(new(1e-9, 0, 0))).ReadRoundFaceMeridian(default);
        await Assert.That(eccentric is null).IsTrue();
        await Assert.That(coaxial is not null).IsTrue();
        var touching = coaxial!(new(5, 6, 30, 31));
        await Assert.That(touching.Status).IsEqualTo(RoundFaceProbeStatus.Empty);
        var clipped = coaxial(new(5, 6, 2, 3));
        await Assert.That(clipped.Status).IsEqualTo(RoundFaceProbeStatus.Piece);
        await Assert.That(clipped.Bounds.Max.X).IsEqualTo(6).Within(1e-12);
        await Assert.That(clipped.Bounds.Min.Z).IsEqualTo(2);
    }

    private static Brep Shaft() => Cylinder(0, 10, 30);
    private static Brep Cylinder(double z, double radius, double height) =>
        BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, z)), radius, height);
    private static Brep Cone(double z, double lower, double upper, double height) =>
        BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(0, 0, z)), lower, upper, height);
    private static BrepRecord Record(Brep body) => BrepConverter.ToRecordWithRadialUses(body);

    private static T RoundTrip<T>(T value) => JsonSerializer.Deserialize<T>(JsonSerializer.Serialize(value))!;

    private static RoundFaceProbeResult Piece(double across, double low, double high) =>
        new(RoundFaceProbeStatus.Piece, new(new(-across, -across, low), new(across, across, high)));

    private static double[] EndValues(RoundFaceEndRecord e) =>
        [Flag(e.Free), Flag(e.Open), Flag(e.CanRunOut), e.Through, Flag(e.Step), e.NeckRadius, e.EndLength, e.RimRadius, Flag(e.IsConical)];

    private static async Task MatchEnd(RoundFaceEndRecord end, double[] expected, string key)
    {
        double[] actual = [.. EndValues(end), RoundFaceOperations.GetRunOut(end), RoundFaceOperations.GetRunPast(end, .1),
            RoundFaceOperations.CarryChamfer(end, 10, 12)];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(MeasurementTolerance).Because($"{key}, entry {i}");
    }

    private static double Flag(bool value) => value ? 1 : 0;

    private static double Refusal(Action action)
    {
        try { action(); }
        catch (RoundFaceQueryException error) { return (int)error.Reason; }
        return -1;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("round_face_ends", "TEDTOOLKIT_ROUND_FACE_ENDS_REFERENCE");
}
