using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSweepReaderTests
{
    [Test]
    public async Task Should_read_STEP_revolutions_and_extrusions_in_their_original_axes()
    {
        var reader = Reader();
        var rust = await ReadRust();
        foreach (var id in new ulong[] { 10, 13, 18, 19, 21 })
        {
            var surface = reader.ReadSurface(id);
            var key = $"surface-{id}";
            await CompareSolidCore(surface, rust[key], key);
        }

        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(10);
        await Assert.That(revolution.ProfileParameterFirst).IsFalse();
        await Compare(Coordinates(revolution.Evaluate(0, 0)), [12, 0, 0], "torus-shaped revolution");
        await Compare(Coordinates(revolution.Evaluate(Math.PI / 2, 0)), [0, 12, 0], "quarter revolution");
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(13);
        await Assert.That(extrusion.TranslationPerUnit).IsEqualTo(new Vector3d(0, 0, 4));
        await Compare(Coordinates(extrusion.Evaluate(Math.PI / 2, .5)), [0, 3, 2], "circle extrusion");
        await Compare(Coordinates(extrusion.Evaluate(-Math.PI / 2, .5)), [0, -3, 2], "unwrapped angular profile");
        var line = (PlacedRevolutionSurface3d)reader.ReadSurface(18);
        await Assert.That(line.Profile).IsTypeOf<Line3d>();
        await Compare(Coordinates(line.Evaluate(Math.PI / 2, -4)), [0, 2, -8], "unbounded line profile");
    }

    [Test]
    public async Task Should_prepare_bounded_sweep_forms_and_round_trip_the_portable_geometry()
    {
        var reader = Reader();
        var original = (PlacedRevolutionSurface3d)reader.ReadSurface(10);
        var roundTrip = Restore(SurfaceConverter.ToRecord(original));
        for (var i = 0; i <= 4; i++)
            await Compare(SurfaceValues(roundTrip, .42 * i, -.2 * i), SurfaceValues(original, .42 * i, -.2 * i), "revolution record");

        var line = (PlacedRevolutionSurface3d)reader.ReadSurface(18);
        var (revolvedSpline, modeled) = line.ToHomogeneousSplineForm(new(0, -2, Math.PI / 2, 3));
        await Assert.That(modeled).IsEqualTo(new Bounds2d(0, -2, 1, 3));
        var restoredRevolution = Restore(SurfaceConverter.ToRecord(revolvedSpline));
        foreach (var angle in new[] { 0d, .33, Math.PI / 2 })
            foreach (var t in new[] { -2d, .25, 3d })
                await Compare(Coordinates(restoredRevolution.Evaluate(ConicSplineForm.ParameterAtAngle(angle), t)),
                    Coordinates(line.Evaluate(angle, t)), "bounded line revolution");

        foreach (var (id, domain) in new[] { (19UL, new Bounds2d(-2, -1, 3, 2)), (21UL, new Bounds2d(.125, -1, .875, 2)) })
        {
            var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(id);
            var restoredExtrusion = Restore(SurfaceConverter.ToRecord(extrusion.ToSplineForm(domain)));
            foreach (var s in new[] { 0d, .267, 1d })
                foreach (var t in new[] { 0d, .48, 1d })
                {
                    var u = domain.Min.X + domain.Width * s;
                    var v = domain.Min.Y + domain.Height * t;
                    await Compare(SurfaceValues(restoredExtrusion, u, v), SurfaceValues(extrusion, u, v), "extrusion record and partials");
                }
        }
    }

    [Test]
    public async Task Should_evaluate_offset_normals_and_analytic_first_partials()
    {
        var reader = Reader();
        var rust = await ReadRust();
        for (var id = 30UL; id <= 39; id++)
        {
            var offset = (StepOffsetSurface)reader.ReadSurface(id);
            await Compare([offset.Distance, Flag(offset.SelfIntersects)], rust[$"surface-data-{id}"], $"offset metadata #{id}");
            var key = $"surface-{id}";
            if (rust.TryGetValue(key, out var source))
                await CompareSolidCore(offset, source, key, numericalNormals: true);
        }
        var cylindrical = (StepOffsetSurface)reader.ReadSurface(30);
        await Compare(SurfaceValues(cylindrical, 0, 1), [6.5, 0, 1, 0, 6.5, 0, 0, 0, 1], "outward cylinder offset");
        var nested = (StepOffsetSurface)reader.ReadSurface(32);
        await Compare(SurfaceValues(nested, 0, 1), [-1.5, 0, 1, 0, -1.5, 0, 0, 0, 1], "nested offset after normal inversion");
        var bilinear = (StepOffsetSurface)reader.ReadSurface(36);
        var n = 1 / Math.Sqrt(1.5);
        await Compare(Coordinates(bilinear.Evaluate(.5, .5)), [.5 - .1 * n, .5 - .1 * n, .25 + .2 * n], "bilinear graph normal");
        var trimmed = (StepOffsetSurface)reader.ReadSurface(37);
        await Assert.That(ReferenceEquals(trimmed.Basis, reader.ReadSurface(26))).IsTrue();
        await Assert.That(trimmed.Basis).IsTypeOf<StepRectangularTrimmedSurface>();
        await Compare(SurfaceValues(trimmed, .4, 1), SurfaceValues(cylindrical, .4, 1), "offset of a trimmed support");
        await Compare(SurfaceValues(reader.ReadSurface(39), 0, 0), [11.5, 0, 0, 0, 11.5, 0, 0, 0, -1.5], "offset of a revolution");
    }

    [Test]
    public async Task Should_allow_zero_offset_and_reject_an_undefined_nested_normal()
    {
        var reader = Reader();
        var skewFree = (StepOffsetSurface)reader.ReadSurface(33);
        await Assert.That(skewFree.SelfIntersects).IsNull();
        await Assert.That(skewFree.Distance).IsEqualTo(0d);
        await Assert.That(skewFree.Evaluate(.5, 2)).IsEqualTo(skewFree.Basis.Evaluate(.5, 2));
        await Compare(SurfaceValues(skewFree, .5, 2), SurfaceValues(skewFree.Basis, .5, 2), "zero offset on a singular basis");
        var collapsed = (StepOffsetSurface)reader.ReadSurface(34);
        await Assert.That(collapsed.Evaluate(0, 1)).IsEqualTo(new Point3d(0, 0, 1));
        var next = reader.ReadSurface(35);
        Action evaluate = () => next.Evaluate(0, 1);
        Action derivative = () => next.EvaluateWithDerivatives(0, 1);
        await Assert.That(evaluate).Throws<ArithmeticException>();
        await Assert.That(derivative).Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_evaluate_directional_curve_offsets_and_keep_the_STEP_logical()
    {
        var reader = Reader();
        var rust = await ReadRust();
        foreach (var id in new ulong[] { 41, 43, 45 })
        {
            var curve = (StepOffsetCurve)reader.ReadCurve(id);
            var data = rust[$"curve-data-{id}"];
            await Compare([curve.Distance, Flag(curve.SelfIntersects), .. Coordinates(curve.ReferenceDirection)],
                data.AsSpan(0, 5).ToArray(), $"curve metadata #{id}");
            await Assert.That(data[5]).IsEqualTo(0d);
        }
        await Assert.That(reader.ReadCurve(43).Evaluate(-9)).IsEqualTo(new Point3d(0, .5, -36));
        await Assert.That(reader.ReadCurve(45).Evaluate(2)).IsEqualTo(reader.ReadCurve(42).Evaluate(2));
        Action parallel = () => reader.ReadCurve(44);
        await Assert.That(parallel).Throws<StepGeometryException>();
        await Assert.That(rust["curve-data-44"][5]).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_inherit_profile_and_basis_units_in_trim_rectangles_and_pcurves()
    {
        var reader = Reader(120);
        var rust = await ReadRust();
        foreach (var id in new ulong[] { 91, 92, 93, 94 })
        {
            var source = (StepSurfaceCurve)reader.ReadCurve(id);
            var curve = (StepParameterCurve)source.Associations.Single();
            var uv = curve.Evaluate(.5);
            await Compare([uv.X, uv.Y], rust[$"uv-{id}"].AsSpan(0, 2).ToArray(), $"swept or offset chart #{id}");
            var lifted = curve.EvaluateOnSurface(.5);
            var expected = rust[$"uv-{id}"].AsSpan(2, 3).ToArray();
            await CompareNumericalNormals(Coordinates(lifted), expected, $"swept or offset lift #{id}");
        }

        var angularProfile = reader.ReadParameterCurve(86);
        await Compare([angularProfile.Evaluate(.5).X, angularProfile.Evaluate(.5).Y],
            [Math.PI / 2, .75 * Math.PI / 180], "two angular parameters");
        await Compare(Coordinates(reader.ReadParameterCurve(87).EvaluateOnSurface(.5)), [0, 76.2, 76.2], "plain translation parameter");
        var rect = (StepRectangularTrimmedSurface)reader.ReadSurface(90);
        await Compare([rect.FirstCorner.X, rect.FirstCorner.Y, rect.SecondCorner.X, rect.SecondCorner.Y],
            rust["rectangle"], "extrusion trim rectangle");
    }

    [Test]
    public async Task Should_reject_invalid_references_and_recursive_offsets()
    {
        var reader = Reader();
        var rust = (await ReadRust())["errors"];
        ulong[] ids = [46, 47, 50, 51, 52, 53, 54];
        await Assert.That(rust.Length).IsEqualTo(ids.Length);
        for (var i = 0; i < ids.Length; i++)
        {
            var id = ids[i];
            Action read = id is 50 or 51 or 52 or 54 ? () => reader.ReadSurface(id) : () => reader.ReadCurve(id);
            await Assert.That(read).Throws<StepGeometryException>().Because($"invalid STEP instance #{id}");
            await Assert.That(rust[i]).IsEqualTo(1d);
        }
    }

    private static ISurface3d Restore(SurfaceRecord surface) =>
        SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(JsonSerializer.Serialize(surface))!);

    private static async Task CompareSolidCore(ISurface3d surface, double[] samples, string key, bool numericalNormals = false)
    {
        for (var i = 0; i < samples.Length; i += 5)
        {
            var actual = Coordinates(surface.Evaluate(samples[i], samples[i + 1]));
            var expected = samples.AsSpan(i + 2, 3).ToArray();
            if (numericalNormals)
                await CompareNumericalNormals(actual, expected, key);
            else
                await Compare(actual, expected, key);
        }
    }
    private static async Task CompareNumericalNormals(double[] actual, double[] expected, string key)
    {
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(Math.Abs(actual[i] - expected[i])).IsLessThanOrEqualTo(2e-8 * Math.Max(1, Math.Abs(expected[i]))).Because(key);
    }

    private static async Task Compare(double[] actual, double[] expected, string key)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await GeometryAssert.Close(actual[i], expected[i], $"{key}, value {i}");
    }

    private static double[] SurfaceValues(ISurface3d surface, double u, double v)
    {
        var (point, du, dv) = surface.EvaluateWithDerivatives(u, v);
        return [.. Coordinates(point), .. Coordinates(du), .. Coordinates(dv)];
    }

    private static double Flag(bool? value) => value is bool flag ? flag ? 1 : 0 : -1;
    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Coordinates(Vector3d vector) => [vector.X, vector.Y, vector.Z];
    private static StepGeometryReader Reader(ulong? context = null) =>
        new(StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp"))), context);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
}
