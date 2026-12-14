using System.Text.Json;
using System.Text.Json.Serialization;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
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

    /// <summary>Checks where the same short ray budget stops in fresh and warmed scenes.</summary>
    [Test]
    public async Task Should_match_fixed_rust_for_short_cold_and_warm_scene_rays()
    {
        var input = TessRaySceneFixture.NativeRayCases().Single(test => test.Name == "interior");
        var cold = await Prepare("interior-cold-150-scene", input.Scene);
        await CheckQuery(cold, input.Ray, input.Name, "cold-150");

        var warm = await Prepare(input.Name, input.Scene);
        await CheckQuery(warm, input.Ray, input.Name, "cold");
        await CheckQuery(warm, input.Ray, input.Name, "warm");
        await CheckQuery(warm, input.Ray, input.Name, "warm-zero");
        await CheckQuery(warm, input.Ray, input.Name, "warm-150");
    }

    /// <summary>Checks exact entry clip endpoints and a ray that stays within the plane of a box wall.</summary>
    [Test]
    public async Task Should_match_fixed_rust_for_clipped_and_coplanar_box_rays()
    {
        var input = TessRaySceneFixture.NativeRayCases().Single(test => test.Name == "interior");
        var scene = await Prepare("box-affine-boundary-scene", input.Scene);
        await CheckQuery(scene, input.Ray with { Lower = 1, Upper = 1.75 }, "clip-exact-lower", "boundary");
        await CheckQuery(scene, input.Ray with { Upper = 1 }, "clip-exact-upper", "boundary");
        var coplanar = new TessRaySceneFixture.RawRay(new(0, 1, 2), new(0, 1, 0), .25, 1.75);
        await CheckQuery(scene, coplanar, "coplanar-interior", "boundary");
    }

    /// <summary>Checks rays on both sides of and exactly on the isolated top face's authored trim.</summary>
    [Test]
    public async Task Should_match_fixed_rust_for_top_face_trim_rays()
    {
        var input = TessRaySceneFixture.NativeRayCases().Single(test => test.Name == "interior");
        var top = input.Scene.Edited with
        {
            Faces = [input.Scene.Edited.Faces[0]],
            Shells = [],
            Regions = [],
        };
        var scene = await Prepare("box-top-trim-scene", new(top, [0], []));
        foreach (var (name, y) in new[]
        {
            ("top-trim-boundary", 0.0),
            ("top-trim-interior", .125),
            ("top-trim-exterior", -.125),
        })
        {
            var ray = new TessRaySceneFixture.RawRay(new(1, y, 6), new(0, 0, -2), 0, 1.75);
            await CheckQuery(scene, ray, name, "boundary");
        }
    }

    /// <summary>Uses a fixed Rust homogeneous net to cull a ray that cannot meet the cylinder.</summary>
    [Test]
    public async Task Should_match_fixed_rust_for_a_ray_outside_the_rational_wall_bound()
    {
        var referenceFile = Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-tess-ray-rational-cylinder.jsonl");
        var expected = File.ReadLines(referenceFile).Skip(1)
            .Select(line => JsonSerializer.Deserialize<TensorObservation>(line, JsonSerializerOptions.Web)!)
            .ToDictionary(entry => (entry.Case, entry.Phase));
        const string outside = "outside-world-slab";
        var body = TessRaySceneFixture.ReadNativeCylinder();
        var prepare = expected[(outside, "prepare")];
        var work = prepare.Initial;
        var ok = BrepRayScene<int>.TryPrepare(body, [0, null, null], [], ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(work).IsEqualTo(prepare.Remaining);

        foreach (var phase in new[] { "cold", "warm" })
        {
            var observation = expected[(outside, phase)];
            work = observation.Initial;
            ok = scene!.TryFront(new(16, 20, 2.5), new(-2, 0, 0), 0, 8, ref work, out var result, out error);
            await Assert.That(ok).IsTrue().Because(phase);
            await Assert.That(error).IsEqualTo(BrepRaySceneError.None).Because(phase);
            await Assert.That(result.Outcome.ToString()).IsEqualTo(observation.Outcome.Kind).Because(phase);
            await Assert.That(result.Depth).IsNull().Because(phase);
            await Assert.That(work).IsEqualTo(observation.Remaining).Because(phase);
        }

        var inside = expected[("wall-interior", "cold")];
        await Assert.That(inside.Outcome.Kind).IsEqualTo("Hit");
        work = inside.Initial;
        ok = scene!.TryFront(new(16, 8, 2.5), new(-2, 0, 0), 0, 8, ref work, out var possible, out error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(possible.Outcome is BrepRaySceneOutcome.Unresolved or BrepRaySceneOutcome.Hit).IsTrue();
    }

    /// <summary>Keeps exact native coefficients bound to the imported record identity.</summary>
    [Test]
    public async Task Should_keep_weighted_hull_provenance_on_the_original_native_import()
    {
        var original = TessRaySceneFixture.ReadNativeCylinder();
        var duplicate = original with { };
        await Assert.That(BrepConverter.ReadNativeRaySpline(original, 0) is HomogeneousSplineSurfaceRecord).IsTrue();
        await Assert.That(BrepConverter.ReadNativeRaySpline(duplicate, 0)).IsNull();
    }

    private sealed record TensorOutcome(string Kind);

    private sealed record TensorObservation(string Case, string Phase, ulong Initial, ulong Remaining, TensorOutcome Outcome);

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
