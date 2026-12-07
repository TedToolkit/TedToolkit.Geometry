using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProfileLineFamilyTests
{
    private static readonly HatchFamilyRecord Solid = new(0, default, 0, 1, []);
    private static readonly HatchFamilyRecord Dashed = Solid with { TangentialStep = -.5, NormalStep = -1, Dashes = [1, 0, 0, -1] };
    private static readonly PlanarProfileRegionRecord Polygon = new(Rectangle(-3, -2, 4, 3), [Rectangle(-1, -.5, 2, 1.5)]);
    private static readonly PlanarProfileRegionRecord Disk = Region(Arc(4, 0, Math.Tau));
    private static readonly PlanarProfileRegionRecord Annulus =
        new(new([Arc(4, Math.PI, Math.PI), Arc(4, 0, Math.PI)]),
            [new([Arc(2, Math.PI, -Math.PI), Arc(2, Math.Tau, -Math.PI)])]);

    [Test]
    [Arguments("polygon")]
    [Arguments("signed-dashes")]
    [Arguments("family-order")]
    [Arguments("disk")]
    [Arguments("reversed-full-arc")]
    [Arguments("annulus")]
    [Arguments("empty-span")]
    [Arguments("negative-dashes")]
    public async Task Should_match_the_portable_marks_in_native_order(string key)
    {
        var native = await ReadNative();
        (PlanarProfileRegionRecord Region, HatchFamilyRecord[] Families) scenario = key switch
        {
            "polygon" => (Polygon, [Solid]),
            "signed-dashes" => (Polygon, [Dashed]),
            "family-order" => (Polygon, [Dashed, Solid]),
            "disk" => (Disk, [Solid]),
            "reversed-full-arc" => (Region(Arc(4, Math.Tau, -Math.Tau)), [Solid]),
            "annulus" => (Annulus, [Solid]),
            "empty-span" => (Disk, []),
            "negative-dashes" => (Polygon, [Solid with { Dashes = [-1, -2] }]),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var marks = HatchOperations.ClipLineFamilies(scenario.Region, scenario.Families);
        var roundTripped = JsonSerializer.Deserialize<HatchMarkRecord[]>(JsonSerializer.Serialize(marks))!;
        List<double> values = [roundTripped.Length];
        foreach (var mark in roundTripped)
        {
            switch (mark)
            {
                case HatchMarkRecord.Line line:
                    values.AddRange([0, line.Start.X, line.Start.Y, line.End.X, line.End.Y]);
                    break;
                case HatchMarkRecord.Dot dot:
                    values.AddRange([1, dot.Position.X, dot.Position.Y, dot.Position.X, dot.Position.Y]);
                    break;
                default:
                    throw new InvalidOperationException("Unexpected portable hatch mark.");
            }
        }
        await SplineSpaceTests.Match(values.ToArray(), native[key], key);
    }

    [Test]
    public async Task Should_match_boundary_refusals_even_when_there_are_no_families()
    {
        var native = await ReadNative();
        var gap = Region(new ProfileLineRecord(default, new(2, 0)),
            new ProfileLineRecord(new(2, 1e-15), new(0, 2)), new ProfileLineRecord(new(0, 2), default));
        var mixed = Region(Arc(1, 0, Math.PI), new ProfileLineRecord(new(-1, 0), new(1, 0)));
        var eccentric = Disk with { Holes = [new([Arc(1, 0, Math.Tau, new(.25, 0))])] };
        var multiple = Annulus with { Holes = [Annulus.Holes[0], Annulus.Holes[0]] };
        var outside = Disk with { Holes = [Disk.Outer] };
        PlanarProfileRegionRecord[] inputs = [gap, mixed, Region(Arc(4, .125, Math.Tau)),
            Region(Arc(4, 0, -Math.Tau)), Region(Arc(4, .125, Math.PI), Arc(4, .125 + Math.PI, Math.PI)),
            Region(Arc(4, 0, Math.PI), Arc(4, Math.PI + 1e-14, Math.PI)), eccentric, multiple, outside,
            Region(Arc(1e-12, 0, Math.Tau, new(1e5, 0)))];
        await SplineSpaceTests.Match([.. inputs.Select(region => Refused(region, []))],
            native["boundary-refusals"], "admission of exact boundaries");
    }

    [Test]
    public async Task Should_match_family_and_cumulative_geometry_limits()
    {
        var native = await ReadNative();
        HatchFamilyRecord[][] inputs =
        [
            [Solid with { NormalStep = -0d }],
            [Solid with { Dashes = [0, -0d] }],
            [Solid with { Dashes = [1, 1, 1, 1, 1, 1, 1] }],
            [Solid with { AngleRadians = 1e6 + 1 }],
            [Solid with { Origin = new(double.NaN, 0) }],
            [Solid with { NormalStep = 1e-5 }],
            Enumerable.Repeat(Solid, 65).ToArray(),
        ];
        await SplineSpaceTests.Match([.. inputs.Select(families => Refused(Disk, families))],
            native["family-refusals"], "admission of families");
        var overPieces = Region([.. Enumerable.Repeat(new ProfileLineRecord(default, new(1, 0)), 8193)]);
        await SplineSpaceTests.Match([Refused(overPieces, [])], native["input-pieces"], "boundary piece limit");
        var atLimit = Enumerable.Repeat(Solid with { Origin = new(0, 50), NormalStep = 100 }, 64).ToArray();
        await Assert.That(HatchOperations.ClipLineFamilies(Disk, atLimit).IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_match_the_dot_profile_and_representability_checks()
    {
        var native = await ReadNative();
        var disk = HatchOperations.CreateDotProfile(new(2, -3), .5)!;
        List<double> values = [disk.Outer.Segments.Length, disk.Holes.Length];
        foreach (var segment in disk.Outer.Segments.Cast<ProfileArcRecord>())
            values.AddRange([segment.Center.X, segment.Center.Y, segment.Radius, segment.StartAngleRadians, segment.SweepRadians]);
        await SplineSpaceTests.Match(values.ToArray(), native["dot-profile"], "dot boundary arcs");
        await SplineSpaceTests.Match([
            MissingDot(default, 0), MissingDot(default, -1), MissingDot(default, double.PositiveInfinity),
            MissingDot(new(double.NaN, 0), 1), MissingDot(new(1e20, 0), 1),
        ], native["dot-representability"], "dot diameter");
        await Assert.That(HatchOperations.ClipLineFamilies(disk, [Solid]).Length).IsEqualTo(1);
    }

    private static double MissingDot(Coordinate2 center, double width) =>
        HatchOperations.CreateDotProfile(center, width) is null ? 1 : 0;

    private static double Refused(PlanarProfileRegionRecord region, ReadOnlySpan<HatchFamilyRecord> families)
    {
        try { _ = HatchOperations.ClipLineFamilies(region, families); }
        catch (ArgumentException) { return 1; }
        catch (InvalidOperationException) { return 1; }
        return 0;
    }

    private static PlanarProfileLoopRecord Rectangle(double x0, double y0, double x1, double y1)
    {
        Coordinate2[] points = [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];
        return new([.. points.Select((point, i) => new ProfileLineRecord(point, points[(i + 1) % points.Length]))]);
    }

    private static PlanarProfileRegionRecord Region(params ProfileSegmentRecord[] segments) => new(new([.. segments]), []);

    private static ProfileArcRecord Arc(double radius, double start, double sweep, Coordinate2 center = default) =>
        new(center, radius, start, sweep);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("profile_line_families", "TEDTOOLKIT_PROFILE_LINE_FAMILY_REFERENCE");
}
