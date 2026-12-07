using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetContourOffsetTests
{
    [Test]
    [Arguments("sharp-line-joint")]
    [Arguments("zero-depth")]
    [Arguments("flip-material-side")]
    [Arguments("turns-back")]
    [Arguments("zero-length")]
    [Arguments("line-too-short")]
    [Arguments("inward-thickness")]
    [Arguments("line-and-circle")]
    [Arguments("shifted-corners-miss")]
    [Arguments("closed-quarter-inward")]
    [Arguments("closed-quarter-outward")]
    [Arguments("long-arc-cut-short")]
    [Arguments("arc-collapses-at-tangency")]
    [Arguments("closed-circular-lens")]
    [Arguments("closed-full-turn")]
    [Arguments("retained-free-form")]
    public async Task Should_match_the_fixed_offset_corners_and_segment_parameters(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("sheet_contour_offset",
            "TEDTOOLKIT_SHEET_CONTOUR_OFFSET_REFERENCE", key)).Record;
        var segments = input.GetProperty("segments").EnumerateArray().Select(ReadSegment).ToArray();
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryOffsetContour(segments, input.GetProperty("depth").GetDouble(),
            input.GetProperty("thickness").GetDouble(), input.GetProperty("left").GetBoolean(), input.GetProperty("smooth").GetDouble(),
            input.GetProperty("closed").GetBoolean(), out var profile, out var refusal);
        var accepted = !expected.TryGetProperty("refusal", out var reason);
        await Assert.That(success).IsEqualTo(accepted).Because(key);
        if (!accepted)
        {
            await Assert.That(refusal.ToString()).IsEqualTo(reason.GetString());
            await Assert.That(profile.IsEmpty).IsTrue();
            return;
        }
        var native = expected.GetProperty("segments").EnumerateArray().Select(ReadSegment).ToArray();
        await Assert.That(profile.Length).IsEqualTo(native.Length);
        for (var i = 0; i < native.Length; i++)
        {
            await Assert.That(profile[i].GetType()).IsEqualTo(native[i].GetType());
            if (profile[i] is ProfileLineRecord line && native[i] is ProfileLineRecord nativeLine)
            {
                await CheckPoint(line.Start, nativeLine.Start);
                await CheckPoint(line.End, nativeLine.End);
            }
            else if (profile[i] is ProfileArcRecord arc && native[i] is ProfileArcRecord nativeArc)
            {
                await CheckPoint(arc.Center, nativeArc.Center);
                await Assert.That(arc.Radius).IsEqualTo(nativeArc.Radius).Within(1e-10);
                await Assert.That(arc.StartAngleRadians).IsEqualTo(nativeArc.StartAngleRadians).Within(1e-10);
                await Assert.That(arc.SweepRadians).IsEqualTo(nativeArc.SweepRadians).Within(1e-10);
            }
            else if (profile[i] is ProfileBezierRecord bezier && native[i] is ProfileBezierRecord nativeBezier)
                await Assert.That(bezier.Controls.SequenceEqual(nativeBezier.Controls)).IsTrue();
        }
    }

    private static ProfileSegmentRecord ReadSegment(JsonElement segment) => segment[0].GetString() switch
    {
        "line" => new ProfileLineRecord(ReadPoint(segment[1]), ReadPoint(segment[2])),
        "arc" => new ProfileArcRecord(ReadPoint(segment[1]), segment[2].GetDouble(), segment[3].GetDouble(), segment[4].GetDouble()),
        "cubic" => new ProfileBezierRecord([ReadPoint(segment[1]), ReadPoint(segment[2]), ReadPoint(segment[3]), ReadPoint(segment[4])]),
        _ => throw new InvalidOperationException("Unknown fixture segment."),
    };

    private static Coordinate2 ReadPoint(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble());

    private static async Task CheckPoint(Coordinate2 actual, Coordinate2 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-10);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-10);
    }
}
