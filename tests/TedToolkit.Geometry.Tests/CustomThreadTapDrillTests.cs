using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class CustomThreadTapDrillTests
{
    private const string Fixture = "custom_thread_drills";
    private const string Override = "TEDTOOLKIT_CUSTOM_THREAD_DRILLS_REFERENCE";

    [Test]
    [Arguments("v60", "Custom 10x1.5x60")]
    [Arguments("tr", "Custom Tr20x2.5")]
    [Arguments("acme", "Custom Acme30x4")]
    [Arguments("metric-buttress", "Custom S21x2.5")]
    [Arguments("inch-buttress", "Custom Butt30x2.5")]
    [Arguments("square", "Custom Square1.125x1")]
    [Arguments("rounds-down", "Custom Tr4.00049x2.5")]
    [Arguments("rounds-up", "Custom Tr4.00051x2.5")]
    [Arguments("half-thousandth", "Custom Square2.0005x1")]
    public async Task Should_match_the_native_basic_drill_and_ordered_diameter_range(string key, string designation)
    {
        var thread = ReadThread(designation);
        var success = thread.TryGetBasicTapDrill(out var drill, out var refusal);
        await Assert.That(success).IsTrue().Because(refusal.ToString());
        var native = await ReadReference(key);
        var nativeDefault = native.GetProperty("default");
        var nativeDrills = native.GetProperty("drills");
        await Assert.That(nativeDrills.GetArrayLength()).IsEqualTo(1);
        await Assert.That(nativeDrills[0].GetProperty("drill").ValueKind).IsEqualTo(JsonValueKind.Null);
        await Assert.That(nativeDefault.GetProperty("from_table").ValueKind).IsEqualTo(JsonValueKind.Null);
        await Assert.That(drill.Diameter).IsEqualTo(native.GetProperty("drill_diameter").GetDouble());
        await Assert.That(drill.Diameter).IsEqualTo(nativeDefault.GetProperty("diameter_mm").GetDouble());
        await Assert.That(drill.Diameter).IsEqualTo(nativeDrills[0].GetProperty("diameter_mm").GetDouble());
        var range = native.GetProperty("range");
        await SplineSpaceTests.Match([drill.MinimumDiameter, drill.MaximumDiameter], [range[0].GetDouble(), range[1].GetDouble()], "drill diameter range");
        await Assert.That(drill.MinimumDiameter).IsEqualTo(Math.Min(drill.Diameter, thread.Dimensions.InternalMinorDiameter));
        await Assert.That(drill.MaximumDiameter).IsEqualTo(Math.Max(drill.Diameter, thread.Dimensions.InternalMinorDiameter));
    }

    [Test]
    public async Task Should_refuse_a_positive_minor_diameter_that_rounds_to_a_zero_drill()
    {
        var thread = ReadThread("Custom Square0.001001x0.001");
        await Assert.That(thread.Dimensions.InternalMinorDiameter).IsGreaterThan(0);
        await Assert.That(thread.TryGetBasicTapDrill(out var drill, out var refusal)).IsFalse();
        await Assert.That(drill).IsEqualTo(default(CustomThreadTapDrill));
        var native = await ReadReference("rounds-to-zero");
        await Assert.That(refusal.Kind).IsEqualTo(CustomThreadRefusalKind.Invalid);
        await Assert.That(refusal.Detail).IsEqualTo(native.GetProperty("why").GetString());
    }

    private static CustomThread ReadThread(string designation) =>
        CustomThread.TryParse(designation, out var thread, out var refusal) ? thread : throw new InvalidOperationException(refusal.ToString());

    private static async Task<JsonElement> ReadReference(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
