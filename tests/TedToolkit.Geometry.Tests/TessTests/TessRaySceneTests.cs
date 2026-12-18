using System.Globalization;
using System.IO.Compression;
using System.Text.Json;
using System.Text.Json.Nodes;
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

    private static readonly Lazy<Dictionary<(string Case, string Phase), TensorObservation>> CylinderObservations = new(() =>
        File.ReadLines(Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-tess-ray-rational-cylinder.jsonl"))
            .Skip(1) // Probe metadata. ReadNativeCylinder verifies the pinned fixture hash.
            .Select(line => JsonSerializer.Deserialize<TensorObservation>(line, JsonSerializerOptions.Web)!)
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

    /// <summary>Checks both slab rejection and the rational wall hit of the native homogeneous net.</summary>
    [Test]
    public Task Should_match_fixed_rust_for_a_ray_outside_the_rational_wall_bound() =>
        CheckCylinderBounds(TessRaySceneFixture.ReadNativeCylinder());

    [Test]
    public async Task Should_requalify_the_original_rational_wall_bound_after_portable_json()
    {
        var body = Reopen(TessRaySceneFixture.ReadNativeCylinder());
        await Assert.That(BrepConverter.ReadNativeRaySpline(body, 0)).IsNull();
        await CheckCylinderBounds(body);
    }

    [Test]
    public async Task Should_validate_both_tensor_axes_before_refusing_an_out_of_range_u_span()
    {
        var square = PolynomialSquare(1);
        var face = square.Faces[0] with { ModeledDomain = new(-1, 0, 1, 1) };
        // face.rs::tensor_bounds stops after the U axis. No slab can exclude the ray at X = 2.
        var work = 21UL; // One face, four controls at four units each, then four U knots.
        var ok = BrepRayScene<int>.TryPrepare(square with { Faces = [face] }, [0], [], ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(work).IsEqualTo(0UL);

        // Sheet::tensor constructs U and V before Axis::spans inspects the U domain.
        // Candidate scan, sort and visit cost 8 + 2 + 1. After 16 + 4 only one unit remains for V.
        work = 32;
        ok = scene!.TryFront(new(2, .5, 2), new(0, 0, -1), 0, 4, ref work, out _, out error);
        await Assert.That(ok).IsFalse();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
        await Assert.That(work).IsEqualTo(1UL);

        work = 36; // Both axes and one final candidate arbitration.
        ok = scene!.TryFront(new(2, .5, 2), new(0, 0, -1), 0, 4, ref work, out var result, out error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(work).IsEqualTo(0UL);
        await Assert.That(result.Outcome).IsEqualTo(BrepRaySceneOutcome.Unresolved);
        await Assert.That(result.Owner).IsNull();
        await Assert.That(result.Depth).IsNull();
    }

    [Test]
    [Arguments(1)]
    [Arguments(4)]
    public async Task Should_certify_the_same_unit_square_on_bilinear_and_quartic_tensor_nets(int degree)
    {
        var work = 8_000_000UL;
        var ok = BrepRayScene<int>.TryPrepare(PolynomialSquare(degree), [37], [], ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        // All Z controls are zero. The world slab at unit ray speed has exact depth [2, 2].
        ok = scene!.TryFront(new(.25, .625, 2), new(0, 0, -1), 0, 4, ref work, out var hit, out error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(hit.Outcome).IsEqualTo(BrepRaySceneOutcome.Hit);
        await Assert.That(hit.Owner.GetValueOrDefault()).IsEqualTo(37);
        await Assert.That(hit.Depth.GetValueOrDefault()).IsEqualTo(new BrepRaySceneInterval(2, 2));

        ok = scene!.TryFront(new(.25, .625, 2), new(0, 0, -1), 0, 2, ref work, out var clipped, out error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(clipped.Outcome).IsEqualTo(BrepRaySceneOutcome.Unresolved);
        await Assert.That(clipped.Owner).IsNull();
        await Assert.That(clipped.Depth).IsNull();
    }

    private static BrepRecord PolynomialSquare(int degree)
    {
        var square = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var axis = Enumerable.Range(0, degree + 1).Select(i => (double)i / degree).ToArray();
        var controls = from u in axis from v in axis select new Coordinate3(u, v, 0);
        double[] knots = [.. Enumerable.Repeat(0d, degree + 1), .. Enumerable.Repeat(1d, degree + 1)];
        var surface = new SplineSurfaceRecord(degree, degree, [.. controls], [.. knots], [.. knots], []);
        var face = square.Faces[0] with { Plane = null, Surface = surface, ModeledDomain = new(0, 0, 1, 1) };
        return square with { Faces = [face] };
    }

    // Work counts below are derived from face.rs::Sheet::tensor, ray_spline.rs::Axis::spans and
    // Grid::insert. These synthetic charts have no saved Rust observations.
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_charge_both_knot_insertions_atomically_and_retry_the_same_ray(bool warm)
    {
        var scene = await PrepareQuadratic(QuadraticSquare());
        var origin = new Point3d(.25, .625, 2);
        if (warm)
            await Hit();

        // 11 candidate units + 4*16 grid + 2*7 validation + 7 U scan = 96.
        // U grows to 5x4 for 12*20+7, then 8 U and 7 V knots bring us to 358.
        // V grows to 5x5 for 12*25+7, then 8 V knots and four 23-unit trims bring us to 765.
        foreach (var (initial, remaining) in new[]
        {
            (342UL, 246UL), (350UL, 7UL), (357UL, 6UL), (664UL, 306UL), (672UL, 7UL), (773UL, 8UL),
        })
        {
            var work = initial;
            var ok = scene.TryFront(origin, new(0, 0, -1), 0, 4, ref work, out _, out var error);
            await Assert.That(ok).IsFalse();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
            await Assert.That(work).IsEqualTo(remaining).Because($"initial work {initial}");
        }
        await Hit();

        async Task Hit()
        {
            // Each of four spans pays 9+153+54 for copy, projection and hull. Only one needs
            // derivative bounds, midpoint, contraction, enclosed depth and trim parity, then arbitration.
            var work = 765UL + 4 * (9 + 153 + 54) + 108 + 384 + 32 + 768 + 64 + 1;
            var ok = scene.TryFront(origin, new(0, 0, -1), 0, 4, ref work, out var hit, out var error);
            await Assert.That(ok).IsTrue();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
            await Assert.That(work).IsEqualTo(0UL);
            await Assert.That(hit).IsEqualTo(new BrepRaySceneResult<int>(BrepRaySceneOutcome.Hit, 37, new(2, 2)));
        }
    }

    [Test]
    [Arguments(.5, .625)]
    [Arguments(.25, .5)]
    public async Task Should_leave_a_root_on_a_shared_bezier_boundary_unresolved(double x, double y)
    {
        var scene = await PrepareQuadratic(QuadraticSquare());
        var work = 8_000_000UL;
        var ok = scene.TryFront(new(x, y, 2), new(0, 0, -1), 0, 4, ref work, out var result, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(result).IsEqualTo(new BrepRaySceneResult<int>(BrepRaySceneOutcome.Unresolved));
    }

    [Test]
    public async Task Should_insert_both_domain_endpoints_before_restricting_the_grid()
    {
        // The chart spans [-1,2] in both axes, but the modeled rectangle and its four trims are [0,1].
        // Each endpoint needs two insertions. The first blend ratio 1/3 is not exactly representable.
        var scene = await PrepareQuadratic(QuadraticSquare([-1, -1, -1, 2, 2, 2]));
        // 65 to first insertion, then U costs 150+187+224+261+10 and V costs 6+342+427+512+597+10.
        var work = 3100UL; // Four trims, one retained 3x3 span rejected by its hull, then final arbitration.
        var ok = scene.TryFront(new(-.125, .625, 2), new(0, 0, -1), 0, 4, ref work, out var miss, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(work).IsEqualTo(0UL);
        await Assert.That(miss).IsEqualTo(new BrepRaySceneResult<int>(BrepRaySceneOutcome.Miss));
        work = 8_000_000;
        ok = scene.TryFront(new(.25, .625, 2), new(0, 0, -1), 0, 4, ref work, out var hit, out error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(hit).IsEqualTo(new BrepRaySceneResult<int>(BrepRaySceneOutcome.Hit, 37, new(2, 2)));
    }

    [Test]
    public async Task Should_refine_numerators_and_weights_together_after_portable_exchange()
    {
        var square = QuadraticSquare();
        var face = square.Faces[0];
        var surface = face.Surface!;
        var weights = Enumerable.Repeat(1d, 16).ToArray();
        weights[5] = 17d / 16;
        weights[10] = 15d / 16;
        var controls = surface.Controls.SetItem(5, new(.25, .25, 1));
        var raw = controls.Select((p, i) => new HomogeneousCoordinate3(
            new(p.X * weights[i], p.Y * weights[i], p.Z * weights[i]), weights[i]));
        face = face with
        {
            Surface = surface with { Controls = controls, Weights = [.. weights] },
            NativeRationalForm = new(2, 2, [.. raw], surface.KnotsU, surface.KnotsV),
        };
        var scene = await PrepareQuadratic(Reopen(square with { Faces = [face] }));
        // At (u,v)=(1/4,3/4) both modified controls have basis product 5/64. W=1 exactly.
        // X and Y each move by -5/2048, and the only raised control contributes Z=85/1024.
        var work = 8_000_000UL;
        var ok = scene.TryFront(new(507d / 2048, 1531d / 2048, 2), new(0, 0, -1), 0, 4, ref work, out var hit, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(hit.Outcome).IsEqualTo(BrepRaySceneOutcome.Hit);
        await Assert.That(hit.Owner.GetValueOrDefault()).IsEqualTo(37);
        var depth = hit.Depth!.Value;
        await Assert.That(depth.Lower).IsLessThanOrEqualTo(2 - 85d / 1024);
        await Assert.That(depth.Upper).IsGreaterThanOrEqualTo(2 - 85d / 1024);
        await Assert.That(depth.Upper - depth.Lower).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_refuse_grid_growth_beyond_the_control_limit_before_charging_for_insertion()
    {
        var scene = await PrepareQuadratic(QuadraticSquare([0, 0, 0, .. Enumerable.Range(1, 125).Select(i => i / 126d), 1, 1, 1]));
        // The original 128x128 grid fits. The first insertion would need 129x128 controls.
        var work = 11UL + 4 * 16384 + 3 * 131 + 1;
        var ok = scene.TryFront(new(.25, .625, 2), new(0, 0, -1), 0, 4, ref work, out var result, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(work).IsEqualTo(0UL);
        await Assert.That(result).IsEqualTo(new BrepRaySceneResult<int>(BrepRaySceneOutcome.Unresolved));
    }

    private static BrepRecord QuadraticSquare(double[]? knots = null)
    {
        var square = PolynomialSquare(2);
        knots ??= [0, 0, 0, .5, 1, 1, 1];
        // Greville abscissae reproduce (u,v,0). The default control coordinates are 0, 1/4, 3/4, 1.
        var axis = Enumerable.Range(0, knots.Length - 3).Select(i => (knots[i + 1] + knots[i + 2]) / 2).ToArray();
        var controls = from u in axis from v in axis select new Coordinate3(u, v, 0);
        var surface = new SplineSurfaceRecord(2, 2, [.. controls], [.. knots], [.. knots], []);
        return square with { Faces = [square.Faces[0] with { Surface = surface }] };
    }

    private static async Task<BrepRayScene<int>> PrepareQuadratic(BrepRecord square)
    {
        var surface = square.Faces[0].Surface!;
        var work = (ulong)(1 + 12 * surface.Controls.Length + surface.KnotsU.Length + surface.KnotsV.Length);
        var ok = BrepRayScene<int>.TryPrepare(square, [37], [], ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(work).IsEqualTo(0UL);
        return scene!;
    }

    [Test]
    [Arguments(false, 100UL, 1UL)]
    [Arguments(true, 100UL, 1UL)]
    [Arguments(false, 300UL, 55UL)]
    [Arguments(true, 300UL, 55UL)]
    public async Task Should_stop_at_the_same_tensor_debit_before_and_after_caching_and_retry(bool warm, ulong initial, ulong remaining)
    {
        const string name = "wall-interior";
        var scene = await PrepareCylinder(TessRaySceneFixture.ReadNativeCylinder(), name);
        var sample = CylinderObservations.Value[(name, "cold")];
        var ray = sample.Ray;
        if (warm)
            await CheckQuery(scene, ray, sample.Expected);

        // ray.rs::prepared replays an unaffordable cache entry. After 27 scene units and 72 grid units,
        // 100 cannot fund the U axis. With 300, three scans of 12 + 4 knots, four 23-unit trims and a
        // six-control copy leave 55 before ray_tensor.rs::prove_with charges 17 units per control.
        var work = initial;
        var ok = scene.TryFront(ray.Origin, ray.Direction, ray.Lower, ray.Upper, ref work, out _, out var error);
        await Assert.That(ok).IsFalse();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
        await Assert.That(work).IsEqualTo(remaining);
        await CheckQuery(scene, ray, sample.Expected);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_spend_the_last_unit_to_arbitrate_the_rational_wall_and_allow_a_retry(bool warm)
    {
        const string name = "wall-interior";
        var scene = await PrepareCylinder(TessRaySceneFixture.ReadNativeCylinder(), name);
        var cold = CylinderObservations.Value[(name, "cold")];
        if (warm)
            await CheckQuery(scene, cold.Ray, cold.Expected);

        // ray.rs::choose spends one final unit for the only candidate. The caps miss the Z slab.
        var sample = CylinderObservations.Value[(name, warm ? "warm" : "cold")];
        var ray = sample.Ray;
        var charge = sample.Initial - sample.Remaining;
        var work = charge - 1;
        var ok = scene.TryFront(ray.Origin, ray.Direction, ray.Lower, ray.Upper, ref work, out _, out var error);
        await Assert.That(ok).IsFalse();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
        await Assert.That(work).IsEqualTo(0UL);
        await CheckQuery(scene, ray, sample.Expected with { Initial = charge, Remaining = 0 });
    }

    [Test]
    [Arguments(0d, 5d)]
    [Arguments(5d, 8d)]
    public async Task Should_leave_a_rational_wall_root_on_a_clip_plane_unresolved(double lower, double upper)
    {
        const string name = "wall-interior";
        var scene = await PrepareCylinder(TessRaySceneFixture.ReadNativeCylinder(), name);
        var sample = CylinderObservations.Value[(name, "cold")];
        var ray = sample.Ray;
        var work = sample.Initial;
        // eval/ray_tensor.rs requires strict containment of the complete depth enclosure.
        var ok = scene.TryFront(ray.Origin, ray.Direction, lower, upper, ref work, out var hit, out var error);
        await Assert.That(ok).IsTrue();
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
        await Assert.That(hit.Outcome).IsEqualTo(BrepRaySceneOutcome.Unresolved);
        await Assert.That(hit.Owner).IsNull();
        await Assert.That(hit.Depth).IsNull();
    }

    [Test]
    public async Task Should_keep_an_adjacent_numerator_even_when_its_projected_coordinate_is_unchanged()
    {
        var original = TessRaySceneFixture.ReadNativeCylinder();
        var raw = (HomogeneousSplineSurfaceRecord)BrepConverter.ReadNativeRaySpline(original, 0)!;
        var (point, weight) = raw.Controls[2];
        var adjacent = Math.BitDecrement(point.X);
        await Assert.That(adjacent / weight).IsEqualTo(point.X / weight);

        // Perturb the original native input before conversion. Multiplying the shared quotient
        // by its weight would lose this bit on one of the two imports.
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "cylinder_r10_h5.json.gz"));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        var native = JsonNode.Parse(gzip)!;
        native["faces"]![0]!["nurbs"]!["homogeneous"]![1]![0]![0] = adjacent;
        var changed = BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(native));
        foreach (var (body, expected) in new[] { (original, point.X), (changed, adjacent) })
        {
            var face = Reopen(body).Faces[0];
            await Assert.That(face.Surface!.Controls[2].X).IsEqualTo(point.X / weight);
            var actual = face.NativeRationalForm!.Controls[2].Numerator.X;
            await Assert.That(BitConverter.DoubleToUInt64Bits(actual)).IsEqualTo(BitConverter.DoubleToUInt64Bits(expected));
            var exported = BrepConverter.ToRecord(BrepConverter.ToKernel(Reopen(body), validateTopology: true));
            var carried = exported.Faces[0].NativeRationalForm!.Controls[2].Numerator.X;
            await Assert.That(BitConverter.DoubleToUInt64Bits(carried)).IsEqualTo(BitConverter.DoubleToUInt64Bits(expected));
        }
    }

    [Test]
    public async Task Should_keep_the_grid_for_an_unchanged_spline_and_drop_it_when_the_surface_changes()
    {
        var original = Reopen(TessRaySceneFixture.ReadNativeCylinder());
        var kernel = BrepConverter.ToKernel(original, validateTopology: true);
        var exported = Reopen(BrepConverter.ToRecordWithRadialUses(kernel));
        await Assert.That(JsonSerializer.Serialize(exported.Faces[0].NativeRationalForm))
            .IsEqualTo(JsonSerializer.Serialize(original.Faces[0].NativeRationalForm));
        await CheckCylinderBounds(exported);

        var moved = BrepConverter.ToRecord(kernel.Translate(new(0, 0, 1)));
        await Assert.That(moved.Faces[0].NativeRationalForm).IsNull();
        var raw = original.Faces[0].NativeRationalForm!;
        var stale = raw with { Controls = raw.Controls.SetItem(0, new(new(1, 2, 3), 1)) };
        var mismatched = original with { Faces = original.Faces.SetItem(0, original.Faces[0] with { NativeRationalForm = stale }) };
        await Assert.That(BrepConverter.ToRecord(BrepConverter.ToKernel(mismatched)).Faces[0].NativeRationalForm).IsNull();
    }

    [Test]
    public async Task Should_debit_the_same_tensor_prefix_on_a_short_budget_after_exchange()
    {
        var body = Reopen(TessRaySceneFixture.ReadNativeCylinder());
        // Three face entries, 4 * 18 controls, 12 and 4 knots, 8 * 18 hull units, then two 64-unit caps.
        foreach (var (initial, remaining) in new[] { (74UL, 71UL), (86UL, 11UL), (90UL, 3UL), (234UL, 143UL), (362UL, 63UL) })
        {
            var work = initial;
            var ok = BrepRayScene<int>.TryPrepare(body, [0, null, null], [], ref work, out var scene, out var error);
            await Assert.That(ok).IsFalse();
            await Assert.That(scene).IsNull();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.ProofWorkExhausted);
            await Assert.That(work).IsEqualTo(remaining);
        }
    }

    [Test]
    public async Task Should_keep_a_possible_blocker_for_missing_stale_or_mismatched_rational_forms()
    {
        var body = Reopen(TessRaySceneFixture.ReadNativeCylinder());
        var face = body.Faces[0];
        var spline = face.Surface!;
        var raw = face.NativeRationalForm!;
        var control = raw.Controls[0];
        var moved = spline with { Controls = spline.Controls.SetItem(0, new(6, 20, 2.5)) };
        var altered = control with { Numerator = new(0, 0, 0) };
        var scaled = control with { Numerator = new(2 * control.Numerator.X, 2 * control.Numerator.Y, 0), Weight = 2 };
        foreach (var changed in new[]
        {
            face with { NativeRationalForm = null },
            face with { Surface = moved },
            face with { NativeRationalForm = raw with { Controls = raw.Controls.SetItem(0, altered) } },
            face with { NativeRationalForm = raw with { Controls = raw.Controls.SetItem(0, scaled) } },
            face with { NativeRationalForm = raw with { KnotsU = raw.KnotsU.SetItem(3, Math.BitDecrement(raw.KnotsU[3])) } },
            face with { NativeRationalForm = raw with { Controls = [] } },
        })
        {
            var edited = body with { Faces = body.Faces.SetItem(0, changed) };
            var work = 8_000_000UL;
            var ok = BrepRayScene<int>.TryPrepare(edited, [0, null, null], [], ref work, out var scene, out var error);
            await Assert.That(ok).IsTrue();
            ok = scene!.TryFront(new(16, 20, 2.5), new(-2, 0, 0), 0, 8, ref work, out var result, out error);
            await Assert.That(ok).IsTrue();
            await Assert.That(error).IsEqualTo(BrepRaySceneError.None);
            await Assert.That(result.Outcome).IsEqualTo(BrepRaySceneOutcome.Unresolved);
            await Assert.That(result.Depth).IsNull();
        }
    }

    private static BrepRecord Reopen(BrepRecord body)
    {
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(body))!;
        reopened.ValidateStructure();
        return reopened;
    }

    private static async Task CheckCylinderBounds(BrepRecord body)
    {
        // The Rust probe starts a fresh scene for each origin and reuses it for all three budgets.
        foreach (var name in new[] { "wall-interior", "outside-world-slab" })
        {
            var scene = await PrepareCylinder(body, name);
            foreach (var phase in new[] { "cold", "warm", "warm-zero" })
            {
                var sample = CylinderObservations.Value[(name, phase)];
                await CheckQuery(scene, sample.Ray, sample.Expected);
            }
        }
    }

    private static async Task<BrepRayScene<int>> PrepareCylinder(BrepRecord body, string name)
    {
        var sample = CylinderObservations.Value[(name, "prepare")];
        await Assert.That(sample.Outcome.Kind).IsEqualTo("Prepared").Because(name);
        await Assert.That(sample.ContextCount).IsEqualTo(0).Because(name);
        var work = sample.Initial;
        var ok = BrepRayScene<int>.TryPrepare(body, sample.Owners, [], ref work, out var scene, out var error);
        await Assert.That(ok).IsTrue().Because(name);
        await Assert.That(error).IsEqualTo(BrepRaySceneError.None).Because(name);
        await Assert.That(work).IsEqualTo(sample.Remaining).Because(name);
        return scene!;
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

    private sealed record TensorOutcome(string Kind, int? Owner, string[]? Bits, string? Proof);

    private sealed record TensorObservation(string Case, string Phase, ulong Initial, ulong Remaining, TensorOutcome Outcome,
        int?[] Owners, [property: JsonPropertyName("context_count")] int ContextCount,
        [property: JsonPropertyName("origin_bits")] string[] OriginBits,
        [property: JsonPropertyName("direction_bits")] string[] DirectionBits,
        [property: JsonPropertyName("range_bits")] string[] RangeBits)
    {
        public TessRaySceneFixture.RawRay Ray => new(
            new(Value(OriginBits[0]), Value(OriginBits[1]), Value(OriginBits[2])),
            new(Value(DirectionBits[0]), Value(DirectionBits[1]), Value(DirectionBits[2])),
            Value(RangeBits[0]), Value(RangeBits[1]));

        public NativeObservation Expected => new(Case, Phase, Initial, Remaining,
            new(Outcome.Kind, Outcome.Owner, Outcome.Bits?.Select(Bits).ToArray(), Outcome.Proof),
            RangeBits.Select(Bits).ToArray());

        private static ulong Bits(string hex) => ulong.Parse(hex, NumberStyles.HexNumber, CultureInfo.InvariantCulture);
        private static double Value(string hex) => BitConverter.UInt64BitsToDouble(Bits(hex));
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

    private static Task CheckQuery(BrepRayScene<int> scene, TessRaySceneFixture.RawRay ray, string name, string phase) =>
        CheckQuery(scene, ray, Observations.Value[(name, phase)]);

    private static async Task CheckQuery(BrepRayScene<int> scene, TessRaySceneFixture.RawRay ray, NativeObservation expected)
    {
        var work = expected.Initial;
        var ok = scene.TryFront(ray.Origin, ray.Direction, ray.Lower, ray.Upper, ref work, out var result, out var error);
        var observation = $"{expected.Case} {expected.Phase}";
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
