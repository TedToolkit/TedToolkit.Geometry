using System.Text.Json;
using System.Text.Json.Serialization;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TessRaySceneTests
{
    private sealed record NativeOutcome(string Kind, int? Owner, ulong[]? Bits, string? Proof);

    private sealed record NativeObservation(string Case, string Phase, ulong Initial, ulong Remaining, NativeOutcome Outcome,
        [property: JsonPropertyName("depth_bits")] ulong[]? DepthBits);

    private static readonly Lazy<Dictionary<(string Case, string Phase), NativeObservation>> Observations = new(() =>
        File.ReadLines(Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-tess-ray-scene.jsonl"))
            .Select(line => JsonSerializer.Deserialize<NativeObservation>(line, JsonSerializerOptions.Web)!)
            .ToDictionary(entry => (entry.Case, entry.Phase)));

    /// <summary>Checks the current Rust dispositions, raw depth endpoint bits and work on cold and warm scenes.</summary>
    [Test]
    [Arguments("interior")]
    [Arguments("finite-clip-miss")]
    [Arguments("finite-clip-exit")]
    [Arguments("foreign")]
    [Arguments("context-tie")]
    [Arguments("context-before")]
    [Arguments("context-behind")]
    public async Task Should_match_fixed_rust_for_native_box_rays(string name)
    {
        var input = TessRaySceneFixture.NativeRayCases().Single(test => test.Name == name);
        var scene = await Prepare(name, input.Scene);
        foreach (var phase in new[] { "cold", "warm", "warm-zero" })
            await CheckQuery(scene, input.Ray, name, phase);
    }

    /// <summary>Checks original range validation and an empty scene's zero work charge.</summary>
    [Test]
    public async Task Should_match_fixed_rust_for_invalid_and_empty_rays()
    {
        var invalid = TessRaySceneFixture.InvalidRays();
        var invalidScene = await Prepare("invalid-query-scene", invalid[0].Scene);
        foreach (var input in invalid)
            await CheckQuery(invalidScene, input.Ray, input.Name, "invalid");

        var empty = TessRaySceneFixture.EmptyRays();
        var emptyScene = await Prepare("empty-scene", empty[0].Scene);
        foreach (var input in empty)
            await CheckQuery(emptyScene, input.Ray, input.Name, "empty");
    }

    /// <summary>Checks owner-count precedence and both scene size limits before any work is charged.</summary>
    [Test]
    public async Task Should_match_fixed_rust_for_scene_preparation_refusals()
    {
        foreach (var fixture in TessRaySceneFixture.InvalidPreparationCases())
        {
            var expected = Observations.Value[(fixture.Name, "prepare")];
            var work = expected.Initial;
            var input = fixture.Scene;
            var ok = BrepRayScene<int>.TryPrepare(input.Edited, input.Owners, input.Context, ref work, out var scene, out var error);
            await Assert.That(ok).IsFalse().Because(fixture.Name);
            await Assert.That(scene).IsNull().Because(fixture.Name);
            await Assert.That(expected.Outcome.Kind).IsEqualTo(fixture.Error).Because(fixture.Name);
            await Assert.That(error.ToString()).IsEqualTo(expected.Outcome.Kind).Because(fixture.Name);
            await Assert.That(work).IsEqualTo(expected.Remaining).Because(fixture.Name);
        }
    }

    private static async Task<BrepRayScene<int>> Prepare(string name, TessRaySceneFixture.SceneInput input)
    {
        var expected = Observations.Value[(name, "prepare")];
        var work = expected.Initial;
        var ok = BrepRayScene<int>.TryPrepare(input.Edited, input.Owners, input.Context, ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue().Because(name);
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None).Because(name);
        await Assert.That(work).IsEqualTo(expected.Remaining).Because(name);
        return scene!;
    }

    private static async Task CheckQuery(BrepRayScene<int> scene, TessRaySceneFixture.RawRay ray, string name, string phase)
    {
        var expected = Observations.Value[(name, phase)];
        var work = expected.Initial;
        var ok = scene.TryFront(ray.Origin, ray.Direction, ray.Lower, ray.Upper, ref work, out var result, out var error);
        var observation = $"{name} {phase}";
        if (double.IsFinite(ray.Lower) && double.IsFinite(ray.Upper))
        {
            await Assert.That(BitConverter.DoubleToUInt64Bits(ray.Lower)).IsEqualTo(expected.DepthBits![0]).Because(observation);
            await Assert.That(BitConverter.DoubleToUInt64Bits(ray.Upper)).IsEqualTo(expected.DepthBits[1]).Because(observation);
        }
        var errorExpected = expected.Outcome.Kind is "InvalidRay" or "Proof";
        await Assert.That(ok).IsEqualTo(!errorExpected).Because(observation);
        var expectedError = expected.Outcome.Kind switch
        {
            "InvalidRay" => BrepRaySceneError.InvalidRay,
            "Proof" => Enum.Parse<BrepRaySceneError>($"Proof{expected.Outcome.Proof}"),
            _ => BrepRaySceneError.None,
        };
        await Assert.That(error).IsEqualTo(expectedError).Because(observation);
        await Assert.That(work).IsEqualTo(expected.Remaining).Because(observation);
        if (errorExpected)
            return;

        await Assert.That(result.Outcome.ToString()).IsEqualTo(expected.Outcome.Kind).Because(observation);
        await Assert.That(result.Owner).IsEqualTo(expected.Outcome.Owner).Because(observation);
        if (expected.Outcome.Bits is not { } bits)
        {
            await Assert.That(result.Depth).IsNull().Because(observation);
            return;
        }
        await Assert.That(result.Depth.HasValue).IsTrue().Because(observation);
        var actualDepth = result.Depth.GetValueOrDefault();
        await Assert.That(BitConverter.DoubleToUInt64Bits(actualDepth.Lower)).IsEqualTo(bits[0]).Because(observation);
        await Assert.That(BitConverter.DoubleToUInt64Bits(actualDepth.Upper)).IsEqualTo(bits[1]).Because(observation);
    }
}
