using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadSizeLimitsTests
{
    private const string Fixture = "thread_size_limits";
    private const string Override = "TEDTOOLKIT_THREAD_SIZE_LIMITS_REFERENCE";

    [Test]
    [Arguments("all")]
    [Arguments("pitch-only")]
    [Arguments("missing-pitch")]
    [Arguments("single")]
    [Arguments("zero-width")]
    [Arguments("empty")]
    [Arguments("zero")]
    [Arguments("nonfinite")]
    [Arguments("inverted")]
    [Arguments("adjacent-overlap")]
    [Arguments("adjacent-touch")]
    [Arguments("missing-pitch-touch")]
    public async Task Should_match_the_native_validation_for_partial_and_complete_limit_rows(string key)
    {
        var limits = key switch
        {
            "all" => new ThreadSizeLimits(new(10, 11), new(8, 9), new(6, 7)),
            "pitch-only" => new(default, new(8, 9), default),
            "missing-pitch" => new(new(Minimum: 10), default, new(Maximum: 7)),
            "single" => new(default, default, new(Maximum: 7)),
            "zero-width" => new(new(10, 10), new(8, 8), new(6, 6)),
            "empty" => default,
            "zero" => new(new(Minimum: 0), default, default),
            "nonfinite" => new(new(Minimum: double.NaN), default, default),
            "inverted" => new(new(10, 9), default, default),
            "adjacent-overlap" => new(new(Minimum: 10), new(Maximum: 10.5), default),
            "adjacent-touch" => new(default, new(Minimum: 8), new(Maximum: 8)),
            "missing-pitch-touch" => new(new(Minimum: 8), default, new(Maximum: 8)),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var native = (await Read(key)).GetProperty("refusal").GetString();
        var actual = limits.GetIssue() switch
        {
            ThreadSizeLimitIssue.None => null,
            ThreadSizeLimitIssue.NoLimits => "no limit of size is given",
            ThreadSizeLimitIssue.InvalidDiameter => "a limit would not be a finite number above zero",
            ThreadSizeLimitIssue.InvertedBounds => "the largest limit of a diameter would be below its smallest",
            ThreadSizeLimitIssue.DiametersOutOfOrder => "the diameters would not be in order, minor below pitch below major",
            var unknown => throw new InvalidOperationException(unknown.ToString()),
        };
        await Assert.That(actual).IsEqualTo(native);
    }

    [Test]
    public async Task Should_convert_the_present_bounds_and_refuse_a_nonfinite_product()
    {
        var inch = new ThreadSizeLimits(new(Maximum: .6234), new(Minimum: .073), new(.000015, .000025));
        await Assert.That(inch.TryConvertInchesToMillimetres(out var millimetres)).IsTrue();
        var native = await Read("inch-rows");
        double?[] bounds = [millimetres.Major.Maximum, millimetres.Major.Minimum, millimetres.Pitch.Maximum, millimetres.Pitch.Minimum,
            millimetres.Minor.Maximum, millimetres.Minor.Minimum];
        await Assert.That(bounds.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < bounds.Length; i++)
        {
            var value = native[i][1];
            await Assert.That(bounds[i]).IsEqualTo(value.ValueKind == JsonValueKind.Null ? (double?)null : value.GetDouble())
                .Because(native[i][0].GetString() ?? "native limit");
        }

        var outOfRange = new ThreadSizeLimits(new(Maximum: double.MaxValue), default, default);
        await Assert.That(!outOfRange.TryConvertInchesToMillimetres(out _)).IsEqualTo((await Read("inch-out-of-range")).GetBoolean());
    }

    [Test]
    [Arguments("round-2675", 2.675, 2)]
    [Arguments("round-even-down", 2.5, 0)]
    [Arguments("round-even-up", 3.5, 0)]
    [Arguments("round-half-four", .03125, 4)]
    [Arguments("round-below-four", .03125, 4)]
    [Arguments("round-above-four", .03125, 4)]
    [Arguments("negative-zero", -1e-200, 22)]
    [Arguments("twenty-two-digits", .12345678901234567, 22)]
    [Arguments("round-whole", 1208925819614629174706176.0, 22)]
    [Arguments("round-over-precision", 1.25, 23)]
    [Arguments("round-nonfinite", double.PositiveInfinity, 4)]
    public async Task Should_round_the_exact_binary_value_and_preserve_the_sign_of_zero(string key, double input, int places)
    {
        var value = key switch
        {
            "round-below-four" => Math.BitDecrement(input),
            "round-above-four" => Math.BitIncrement(input),
            _ => input,
        };
        var native = await Read(key);
        var success = ThreadNumberRounding.TryRoundToEven(value, places, out var rounded);
        await Assert.That(success).IsEqualTo(native.ValueKind != JsonValueKind.Null);
        if (success)
        {
            var bits = BitConverter.DoubleToUInt64Bits(rounded).ToString("x16", CultureInfo.InvariantCulture);
            await Assert.That(bits).IsEqualTo(native.GetString());
        }
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
