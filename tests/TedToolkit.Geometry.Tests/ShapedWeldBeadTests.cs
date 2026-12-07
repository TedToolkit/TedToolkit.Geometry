using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ShapedWeldBeadTests
{
    private static readonly SetbackChamferRecord Rails = new(5, 5, Math.PI / 2);
    private static readonly Coordinate3 Start = new(0, 3, 10);
    private static readonly Coordinate3 End = new(100, 3, 10);
    private static readonly Coordinate3 First = new(0, 1, 0);
    private static readonly Coordinate3 Second = new(0, 0, 1);

    [Test]
    [Arguments(WeldBeadEnd.Taper, WeldBeadEnd.Taper, 0d, false, 9)]
    [Arguments(WeldBeadEnd.Taper, WeldBeadEnd.Round, .8d, false, 9)]
    [Arguments(WeldBeadEnd.Square, WeldBeadEnd.Round, -.5d, true, 7)]
    public async Task Should_close_the_support_strips_at_the_same_tip_and_keep_the_expected_volume(
        WeldBeadEnd start, WeldBeadEnd end, double sagitta, bool swapSupports, int faces)
    {
        var first = swapSupports ? Second : First;
        var second = swapSupports ? First : Second;
        var spans = new WeldBeadSpan[] { new(.1, .6) };
        var created = WeldBeadOperations.TryCreateStraightSolids(Start, End, first, second, Rails, sagitta, spans,
            start, end, out var records, out var failure, fitTolerance: 1e-5);
        await Assert.That(created).IsTrue().Because(failure.ToString());
        var json = JsonSerializer.Serialize(records.Single());
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(faces);
        var measured = WeldBeadOperations.TryMeasureSection(Rails, sagitta, out var section, out _);
        await Assert.That(measured).IsTrue();
        var height = 5 / Math.Sqrt(2) + Math.Max(0, sagitta);
        var effectiveLength = 50 - MissingLength(start, height) - MissingLength(end, height);
        await Assert.That(body.GetVolume(1e-6)).IsEqualTo(section.Area * effectiveLength).Within(.002);
    }

    [Test]
    public async Task Should_refuse_the_whole_request_when_a_later_span_is_too_short()
    {
        var spans = new WeldBeadSpan[] { new(.1, .6), new(.8, .81) };
        var created = WeldBeadOperations.TryCreateStraightSolids(Start, End, First, Second, Rails, 0, spans,
            WeldBeadEnd.Taper, WeldBeadEnd.Round, out var records, out var failure);
        await Assert.That(created).IsFalse();
        await Assert.That(records.IsEmpty).IsTrue();
        await Assert.That(failure.Reason).IsEqualTo(StraightWeldBeadRefusal.EndZones);
    }

    [Test]
    public async Task Should_report_a_sagitta_retry_only_if_the_span_holds_both_tapers()
    {
        var shortSpan = new WeldBeadSpan[] { new(.4, .55) };
        var longSpan = new WeldBeadSpan[] { new(.3, .7) };
        var shortAccepted = WeldBeadOperations.TryCreateStraightSolids(Start, End, First, Second, Rails, 20, shortSpan,
            WeldBeadEnd.Taper, WeldBeadEnd.Taper, out _, out var shortFailure);
        await Assert.That(shortAccepted).IsFalse();
        await Assert.That(shortFailure.Reason).IsEqualTo(StraightWeldBeadRefusal.EndZones);
        var longAccepted = WeldBeadOperations.TryCreateStraightSolids(Start, End, First, Second, Rails, 20, longSpan,
            WeldBeadEnd.Taper, WeldBeadEnd.Taper, out _, out var longFailure);
        await Assert.That(longAccepted).IsFalse();
        await Assert.That(longFailure.Reason).IsEqualTo(StraightWeldBeadRefusal.Section);
        await Assert.That(longFailure.SectionFailure.SuggestedMagnitude.HasValue).IsTrue();
    }

    private static double MissingLength(WeldBeadEnd shape, double height) => shape switch
    {
        WeldBeadEnd.Taper => 2 * height / 3,
        WeldBeadEnd.Round => 5d / 3,
        _ => 0,
    };
}
