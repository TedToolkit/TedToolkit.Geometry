using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class DirectionalExtrusionTests
{
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("long-direction", 0d, 0d, 7d, 3d, false, false)]
    [Arguments("oblique", 3d, 0d, 4d, 5d, false, false)]
    [Arguments("draft-up", 0d, 0d, 5d, 1d, true, false)]
    [Arguments("draft-down", 0d, 0d, -5d, 1d, true, false)]
    [Arguments("draft-reversed", 0d, 0d, 5d, 1d, true, true)]
    public async Task Should_extrude_a_closed_profile_the_given_distance_and_compare_the_solid(
        string key, double x, double y, double z, double distance, bool taper, bool reverse)
    {
        var body = BrepPrimitives.CreateExtrusion(Square(reverse), new(x, y, z), distance,
            taper ? new ExtrusionDraft(10) : null);
        await Compare(body, key, meshFaces: true);
    }

    [Test]
    [Arguments("draft-open", 0d, 1d, 1d, true, true)]
    [Arguments("draft-across", .001, 1d, 1d, true, false)]
    [Arguments("draft-near-normal", .000001, 1d, 1d, true, false)]
    [Arguments("zero-axis", 0d, 0d, 1d, false, false)]
    [Arguments("zero-distance", 0d, 1d, 0d, false, false)]
    [Arguments("negative-distance", 0d, 1d, -1d, false, false)]
    public async Task Should_refuse_the_same_invalid_profiles_displacements_and_directions(
        string key, double y, double z, double distance, bool taper, bool open)
    {
        var native = (await ReadNative())["extrusion-" + key];
        await Assert.That(native.SequenceEqual([0])).IsTrue();
        var curves = Square(false);
        Action extrude = () => BrepPrimitives.CreateExtrusion(open ? curves.AsSpan(0, 3) : curves, new(0, y, z), distance,
            taper ? new ExtrusionDraft(10) : null);
        if (distance <= 0)
            await Assert.That(extrude).Throws<ArgumentOutOfRangeException>();
        else
            await Assert.That(extrude).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_close_a_loop_with_a_very_short_cubic_and_keep_its_swept_wall()
    {
        Point3d[] points = [new(6.505, 14.3, 0), new(6.5084, 14.2944, 0), new(6.5134, 14.2944, 0), new(6.53, 14.3, 0)];
        var shortCubic = new BSplineCurve(3, points, [0, 0, 0, 0, 1, 1, 1, 1]);
        var body = BrepPrimitives.CreateExtrusion([shortCubic, new LineSegment3d(points[3], points[0])], Z, 1);
        await Compare(body, "short-cubic", meshFaces: true);
    }

    [Test]
    [Arguments("tiny", .00003, true)]
    [Arguments("short", .00017, true)]
    [Arguments("small", .00039, true)]
    [Arguments("tiny", .00003, false)]
    [Arguments("short", .00017, false)]
    [Arguments("small", .00039, false)]
    public async Task Should_keep_the_short_walls_and_both_profile_copies_of_an_open_sheet(string scale, double length, bool closed)
    {
        var profile = Lines([default, new(10, 0, 0), new(10, 10, 0), new(length, 10, 0), new(0, 10, 0)]);
        var body = BrepPrimitives.CreateExtrusion(closed ? profile : profile.AsSpan(0, 4), Z, 1.2, capEnds: false);
        await Compare(body, $"{scale}-{(closed ? "closed" : "open")}-strip", meshFaces: false);
        var copies = body.Edges.ToArray().Count(edge =>
            Math.Abs(edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Max)).Length - length) < 1e-12);
        await Assert.That(copies).IsEqualTo(2);
    }

    internal static async Task Compare(Brep body, string key, bool meshFaces)
    {
        var native = (await ReadNative())["extrusion-" + key];
        await Assert.That(native[0]).IsEqualTo(1d);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.Faces.Length).IsEqualTo((int)native[1]).Because(key);
        await Assert.That(rebuilt.Edges.Length).IsEqualTo((int)native[2]).Because(key);
        await Assert.That(rebuilt.Vertices.Length).IsEqualTo((int)native[3]).Because(key);
        await Assert.That(rebuilt.IsManifoldSolid).IsEqualTo(native[4] == 1).Because(key);
        var bounds = rebuilt.GetBounds(BrepBoundsMode.Tight, modelTolerance: 0);
        await Assert.That(bounds.Min.OffsetFrom(new(native[5], native[6], native[7])).Length).IsEqualTo(0d).Within(1e-7);
        await Assert.That(bounds.Max.OffsetFrom(new(native[8], native[9], native[10])).Length).IsEqualTo(0d).Within(1e-7);
        if (rebuilt.IsManifoldSolid)
            await Assert.That(BrepOperations.Measure(record, 1e-9).Volume).IsEqualTo(native[11]).Within(Math.Max(1e-11, native[11] * 1e-8));
        if (meshFaces)
            await Assert.That(BrepTessellator.TessellateAll(record).GetFacesWithTriangles(record.Faces.Length).All(face => face)).IsTrue();
    }

    private static ICurve3d[] Square(bool reverse)
    {
        Point3d[] points = [default, new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)];
        if (reverse)
            (points[1], points[3]) = (points[3], points[1]);
        return Lines(points);
    }

    internal static ICurve3d[] Lines(Point3d[] points) =>
        [.. Enumerable.Range(0, points.Length).Select(i => (ICurve3d)new LineSegment3d(points[i], points[(i + 1) % points.Length]))];

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");
}
