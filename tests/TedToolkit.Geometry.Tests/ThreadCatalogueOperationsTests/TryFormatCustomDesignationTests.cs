using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.ThreadCatalogueOperationsTests;

internal sealed class TryFormatCustomDesignationTests
{
    private const string Fixture = "custom_threads";
    private const string Override = "TEDTOOLKIT_CUSTOM_THREADS_REFERENCE";

    /// <summary>Formats the V, trapezoidal and inch buttress designations from the pinned portable API cases.</summary>
    [Test]
    [Arguments(CustomThreadFormRecord.V, 60d, 10d, 1.5d, "Custom 10x1.5x60")]
    [Arguments(CustomThreadFormRecord.Trapezoidal, null, 20d, 2.5d, "Custom Tr20x2.5")]
    [Arguments(CustomThreadFormRecord.InchButtress, null, 50.8d, 6.35d, "Custom Butt50.8x6.35")]
    public async Task Should_match_the_pinned_portable_designation(CustomThreadFormRecord form, double? angle, double majorDiameter,
        double pitch, string expected)
    {
        var result = ThreadCatalogueOperations.TryFormatCustomDesignation(new(form, angle), majorDiameter, pitch,
            out var designation, out var refusal);

        await Assert.That(result).IsTrue();
        await Assert.That(designation).IsEqualTo(expected);
        await Assert.That(refusal).IsNull();
    }

    /// <summary>Rounds dimensions and the V angle to the pinned six-decimal designation.</summary>
    [Test]
    public async Task Should_round_all_designation_numbers_to_six_decimal_places()
    {
        var (expected, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "rounded");
        var result = ThreadCatalogueOperations.TryFormatCustomDesignation(new(CustomThreadFormRecord.V, 47.1234565), 12.1234565, 1.1234565,
            out var designation, out var refusal);

        await Assert.That(result).IsTrue();
        await Assert.That(designation).IsEqualTo(expected.GetProperty("designation").GetString());
        await Assert.That(refusal).IsNull();
    }

    /// <summary>Returns the native angle error before checking dimensions and leaves the designation null.</summary>
    [Test]
    [Arguments(10d)]
    [Arguments(double.NaN)]
    public async Task Should_refuse_an_angle_below_the_pinned_profile_range(double majorDiameter)
    {
        var (expected, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "angle-range");
        var result = ThreadCatalogueOperations.TryFormatCustomDesignation(new(CustomThreadFormRecord.V, 19), majorDiameter, 1.5,
            out var designation, out var refusal);

        await Assert.That(result).IsFalse();
        await Assert.That(designation).IsNull();
        await Assert.That(refusal).IsEqualTo(new ThreadGrooveRefusalRecord(ThreadGrooveRefusalKindRecord.Invalid,
            Detail: expected.GetProperty("detail").GetString()));
    }

    /// <summary>Preserves the pinned nonfinite input diagnostic and the numeric bounds on an out-of-range pitch.</summary>
    [Test]
    [Arguments("nonfinite-size", double.PositiveInfinity)]
    [Arguments("range-pitch", 11d)]
    [Arguments("pitch-rounds-to-zero", 1e-8)]
    public async Task Should_return_the_pinned_numeric_pitch_diagnostic(string key, double pitch)
    {
        var (expected, _) = await SolidCoreReference.ReadRecord(Fixture, Override, key);
        var result = ThreadCatalogueOperations.TryFormatCustomDesignation(new(CustomThreadFormRecord.Square, null), 10, pitch,
            out var designation, out var refusal);

        var kind = Enum.Parse<ThreadGrooveRefusalKindRecord>(expected.GetProperty("kind").GetString()!);
        var diagnostic = new ThreadGrooveRefusalRecord(kind, "pitchMillimetres",
            Number(expected, "value"), Number(expected, "above"), Number(expected, "up_to"));
        await Assert.That(result).IsFalse();
        await Assert.That(designation).IsNull();
        await Assert.That(refusal).IsEqualTo(diagnostic);

        static double? Number(JsonElement row, string name) =>
            row.TryGetProperty(name, out var number) ? number.GetDouble() : null;
    }
}
