using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetFeatureSectionTests
{
    [Test]
    [Arguments("world-flat")]
    [Arguments("tilted-flat")]
    [Arguments("area-neutral")]
    [Arguments("empty")]
    [Arguments("zero-thickness")]
    [Arguments("nonfinite-thickness")]
    [Arguments("invalid-second-hole")]
    [Arguments("nonfinite-center")]
    public async Task Should_match_pinned_planar_perforation_mass_properties(string key)
    {
        var input = await ReadCase(key);
        var frame = new FrameRecord(Point3(input.GetProperty("origin")), Point3(input.GetProperty("x")), Point3(input.GetProperty("y")));
        var holes = input.GetProperty("holes").EnumerateArray().Select(value => new SheetHoleRecord(Point(value[0]), Number(value[1]))).ToArray();
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryMeasureFlatHoles(frame, holes, Number(input.GetProperty("thickness")), out var masses,
            out var refusal);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because(key);
        if (!success)
        {
            await Assert.That(masses.IsEmpty).IsTrue();
            await Assert.That(refusal.ToString()).IsEqualTo(reason.GetString());
            return;
        }
        var natives = expected.GetProperty("masses");
        await Assert.That(masses.Length).IsEqualTo(natives.GetArrayLength());
        for (var i = 0; i < masses.Length; i++)
        {
            var mass = masses[i];
            var native = natives[i];
            await Check(mass.RemovedVolume, native.GetProperty("volume"));
            await Check(mass.SurfaceAreaChange, native.GetProperty("area"));
            var center = native.GetProperty("centroid");
            await Check(mass.Centroid.X, center[0]);
            await Check(mass.Centroid.Y, center[1]);
            await Check(mass.Centroid.Z, center[2]);
            var inertia = native.GetProperty("inertia");
            await Check(mass.InertiaDiagonal.X, inertia[0][0]);
            await Check(mass.InertiaDiagonal.Y, inertia[1][1]);
            await Check(mass.InertiaDiagonal.Z, inertia[2][2]);
            await Check(mass.InertiaOffDiagonal.X, inertia[1][2]);
            await Check(mass.InertiaOffDiagonal.Y, inertia[2][0]);
            await Check(mass.InertiaOffDiagonal.Z, inertia[0][1]);
        }
    }

    [Test]
    [Arguments("oblique-bead")]
    [Arguments("reversed-far-bead")]
    [Arguments("invalid-bead-thickness")]
    [Arguments("degenerate-centerline")]
    [Arguments("negative-depth")]
    [Arguments("angle-limit")]
    [Arguments("radius-limit")]
    [Arguments("gentle-bend")]
    [Arguments("shallow-flanks")]
    [Arguments("shallow-ramps")]
    [Arguments("missing-crown")]
    [Arguments("short-centerline")]
    public async Task Should_match_the_pinned_bead_footprint_and_geometric_limits(string key)
    {
        var input = await ReadCase(key);
        var section = input.GetProperty("section");
        var bead = new SheetBeadRecord(input.GetProperty("panel").GetInt32(), Point(input.GetProperty("start")),
            Point(input.GetProperty("end")), input.GetProperty("far").GetBoolean(),
            new(Number(section[0]), Number(section[1]), Number(section[2]), Number(section[3]), Number(section[4]), Number(section[5])));
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryGetBeadFootprint(bead, Number(input.GetProperty("thickness")), out var corners, out var failure);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because(key);
        if (!success)
        {
            await Assert.That(corners.IsEmpty).IsTrue();
            await Assert.That(failure.Reason.ToString()).IsEqualTo(reason.GetString());
            await CheckOptional(failure.AngleRadians, expected, "angle");
            await CheckOptional(failure.RequiredSize, expected, "limit");
            await CheckOptional(failure.MeasuredRise, expected, "rise");
            return;
        }
        var native = expected.GetProperty("corners");
        await Assert.That(corners.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < corners.Length; i++)
        {
            await Check(corners[i].X, native[i][0]);
            await Check(corners[i].Y, native[i][1]);
        }
    }

    [Test]
    [Arguments("specified-crown")]
    [Arguments("zero-crown")]
    [Arguments("signed-rise")]
    [Arguments("crown-equals-width")]
    [Arguments("crown-below-zero")]
    [Arguments("nonfinite-depth")]
    public async Task Should_match_the_pinned_flank_angle_or_crown_refusal(string key)
    {
        var input = await ReadCase(key);
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryGetBeadFlankAngle(Number(input.GetProperty("depth")),
            Number(input.GetProperty("width")), Number(input.GetProperty("crown")), out var angle, out var refusal);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because(key);
        if (success)
            await Check(angle, expected.GetProperty("angle"));
        else
            await Assert.That(refusal.ToString()).IsEqualTo(reason.GetString());
    }

    private static async Task CheckOptional(double? actual, JsonElement expected, string key)
    {
        await Assert.That(actual.HasValue).IsEqualTo(expected.TryGetProperty(key, out var value)).Because(key);
        if (actual is { } finite)
            await Check(finite, value);
    }

    private static async Task Check(double actual, JsonElement value)
    {
        var expected = value.GetDouble();
        await Assert.That(actual).IsEqualTo(expected).Within(2e-12 * Math.Max(1, Math.Abs(expected)));
    }

    private static async Task<JsonElement> ReadCase(string key) =>
        (await SolidCoreReference.ReadRecord("sheet_feature_sections", "TEDTOOLKIT_SHEET_FEATURE_SECTIONS_REFERENCE", key)).Record;

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.Null ? double.NaN : value.GetDouble();
    private static Coordinate2 Point(JsonElement point) => new(Number(point[0]), Number(point[1]));
    private static Coordinate3 Point3(JsonElement point) => new(Number(point[0]), Number(point[1]), Number(point[2]));
}
