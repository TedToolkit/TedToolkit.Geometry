using System.Collections.Immutable;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormControlTransformTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly Coordinate3 Point = new(5.5, 4, 8);
    private static readonly Coordinate3 Pivot = new(4, 5, 6);
    private static readonly FormTransformAxesRecord Axes = new(Y, new(-1, 0, 0), Z);
    private static readonly Coordinate3 Delta = new(2, -3, 4);
    private const double Weight = .375;

    [Test]
    public async Task Should_match_native_weighted_scale_fixed_axis_order_and_translation()
    {
        var native = await ReadNative();
        var factors = new Coordinate3(3, -.5, 1.75);
        var lengths = new Coordinate3(.75, -2, .5);
        var radians = new Coordinate3(.2, -.3, 1.1);
        var translated = FormEditingOperations.Translate(Point, Delta, Weight);
        var scaled = FormEditingOperations.Scale(Point, Pivot, Axes, factors, Weight);
        await Assert.That(FormEditingOperations.TryRotate(Point, Pivot, new(0, 0, 3), Math.PI / 2, Weight, out var rotated)).IsTrue();
        await Assert.That(FormEditingOperations.TryTransform(Point, Pivot, Axes, lengths, radians, factors, Weight, out var composed)).IsTrue();
        await Assert.That(FormEditingOperations.TryTransform(Point, Pivot, Axes, lengths, radians, factors, 1, out var full)).IsTrue();
        await Assert.That(FormEditingOperations.TryTransform(Point, Pivot, Axes, lengths, radians, factors, 0, out var unchanged)).IsTrue();
        await SplineSpaceTests.Match([.. Values(translated), .. Values(scaled), .. Values(rotated),
            .. Values(composed), .. Values(full), .. Values(unchanged)], native["weighted-transforms"], "weighted transforms");
        await Assert.That(unchanged).IsEqualTo(Point);
        var initialRadius = Distance(Point, Pivot);
        await Assert.That(Math.Abs(Distance(rotated, Pivot) - initialRadius)).IsLessThan(1e-12);
        await Assert.That(FormEditingOperations.TryTransform(Pivot, Pivot, Axes, default, radians, factors, Weight, out var fixedPoint)).IsTrue();
        await Assert.That(fixedPoint).IsEqualTo(Pivot);
    }

    [Test]
    public async Task Should_match_native_frame_measurement_and_oriented_scale_factors()
    {
        var native = await ReadNative();
        var (length, components) = FormEditingOperations.MeasureTranslation(Delta, Axes);
        var factors = FormEditingOperations.GetScaleFactors(Delta, 2, Axes);
        var uniform = FormEditingOperations.GetUniformScaleFactor(Delta, 2, X, Z);
        var canonical = new FormTransformAxesRecord(X, Y, Z);
        var unbounded = FormEditingOperations.GetScaleFactors(Delta, 0, canonical);
        var indeterminate = FormEditingOperations.GetScaleFactors(Z, 0, canonical);
        await SplineSpaceTests.Match([length, .. Values(components), .. Values(factors), uniform, uniform, uniform,
            .. Values(unbounded).Where(double.IsFinite), .. Values(indeterminate).Where(double.IsFinite)],
            native["measure-and-scale"], "frame measures");
        await Assert.That(unbounded.Y).IsEqualTo(.001);
        await Assert.That(double.IsPositiveInfinity(unbounded.X)).IsTrue();
        await Assert.That(components).IsEqualTo(new Coordinate3(-3, -2, 4));
    }

    [Test]
    public async Task Should_match_native_constrained_quantization_and_exact_half_steps()
    {
        var native = await ReadNative();
        var normal = new Coordinate3(.6, .8, 0);
        await Assert.That(FormEditingOperations.TryGetPlaneAxes(normal, X, out var axes)).IsTrue();
        var delta = Read(axes.X).Scale(1.4).Add(Read(axes.Y).Scale(.6)).Add(Read(normal).Scale(12));
        var axis = new Coordinate3(0, 0, 2);
        await Assert.That(FormEditingOperations.TryQuantizeDisplacement(Write(delta), 1, axes.X, axes.Y, out var plane)).IsTrue();
        await Assert.That(FormEditingOperations.TryQuantizeDisplacement(new(4, 0, .5), 1, axis, null, out var positive)).IsTrue();
        await Assert.That(FormEditingOperations.TryQuantizeDisplacement(new(0, 0, -.5), 1, axis, null, out var negative)).IsTrue();
        await Assert.That(FormEditingOperations.TryQuantizeDisplacement(new(0, 0, 4_503_599_627_370_496), 1, axis, null, out var maximum)).IsTrue();
        await SplineSpaceTests.Match([.. Values(axes.X), .. Values(axes.Y), .. Values(plane), .. Values(positive),
            .. Values(negative), .. Values(maximum)], native["snap-frame"], "constrained quantization");
        await Assert.That(Math.Abs(Read(plane).Dot(Read(normal)))).IsLessThan(1e-12);
        await Assert.That(positive).IsEqualTo(Z);
        await Assert.That(negative).IsEqualTo(new Coordinate3(0, 0, -1));
        await Assert.That(maximum.Z).IsEqualTo(4_503_599_627_370_496d);
    }

    [Test]
    public async Task Should_match_native_transform_and_quantization_refusals()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([
            Flag(!FormEditingOperations.TryRotate(Point, Pivot, default, 1, 0, out _)),
            Flag(!FormEditingOperations.TryRotate(Point, Pivot, X, double.NaN, 1, out _)),
            Flag(!FormEditingOperations.TryTransform(Point, Pivot, Axes, new(double.PositiveInfinity, 1, 1),
                default, new(1, 1, 1), 1, out _)),
            Flag(!FormEditingOperations.TryGetPlaneAxes(X, X, out _)),
            Flag(!FormDisplacementFrame3d.TryCreateAxis(new(1e-9, 0, 0), out _)),
            Flag(!FormDisplacementFrame3d.TryCreatePlane(new(1, 0, 0), new(1, 1, 0), out _)),
            Flag(!FormEditingOperations.TryQuantizeDisplacement(new(0, 0, 4_503_599_627_370_497), 1, Z, null, out _)),
            Flag(!FormEditingOperations.TryQuantizeDisplacement(X, double.NaN, X, Y, out _)),
            Flag(!FormEditingOperations.TryQuantizeDisplacement(X, 0, X, null, out _)),
        ], native["transform-refusals"], "weighted transform refusals");
    }

    [Test]
    [Arguments("smooth", FormControlFalloff.Smooth)]
    [Arguments("linear", FormControlFalloff.Linear)]
    [Arguments("quadratic", FormControlFalloff.Quadratic)]
    [Arguments("radius-and-island", FormControlFalloff.Linear)]
    public async Task Should_match_native_edge_distance_weights_and_control_eligibility(string key, FormControlFalloff falloff)
    {
        var native = await ReadNative();
        Coordinate3[] points = [default, X, new(1, 1, 0), Y, default, new(2, 1, 0), new(2, 0, 0), new(1.00001, 0, 0)];
        ImmutableArray<int>[] faces = [[0, 1, 2, 3], [1, 6, 5, 2], [0, 4], []];
        var cutoff = key == "radius-and-island";
        var status = FormEditingOperations.GetWeights(points, faces, cutoff ? [7, 0] : [3, 1, 0, 0],
            [7, 6, 5, 4, 3, 2, 0], [6, 3, 6], cutoff ? 2 : 3.25, falloff, out var weights);
        await Assert.That(status).IsEqualTo(FormControlWeightStatus.Success);
        await SplineSpaceTests.Match(weights.SelectMany(weight => new double[] { weight.Index, weight.Weight }).ToArray(),
            native[key], key);
        await Assert.That(weights[0]).IsEqualTo(new FormControlWeight(0, 1));
        await Assert.That(weights.Any(weight => weight.Index is 1 or 3 or 6)).IsFalse();
        await Assert.That(weights.Any(weight => weight.Index == 7)).IsEqualTo(cutoff);
    }

    [Test]
    public async Task Should_match_native_weight_errors_and_validate_limits_before_copying()
    {
        var native = await ReadNative();
        Coordinate3[] points = [default, X, new(1, 1, 0), Y];
        var tooMany = new int[262_145];
        await SplineSpaceTests.Match([
            (double)FormEditingOperations.GetWeights(points, [], [], [], [], double.NaN, FormControlFalloff.Smooth, out _),
            (double)FormEditingOperations.GetWeights(points, [], [], [], [], 1, (FormControlFalloff)3, out _),
            (double)FormEditingOperations.GetWeights(points, [], [], [], [8], 1, FormControlFalloff.Smooth, out _),
            (double)FormEditingOperations.GetWeights(points, [[0, 8]], [], [], [], 1, FormControlFalloff.Smooth, out _),
            (double)FormEditingOperations.GetWeights([default, new(1e200, 0, 0)], [[0, 1]], [], [], [], 1, FormControlFalloff.Smooth, out _),
            (double)FormEditingOperations.GetWeights(new Coordinate3[FormControlInfluence3d.MaximumPoints + 1], [], [], [], [],
                double.NaN, FormControlFalloff.Smooth, out _),
            (double)FormEditingOperations.GetWeights(points, [[.. tooMany]], [], [], [], 1, FormControlFalloff.Smooth, out _),
        ], native["weight-refusals"], "weight refusals");
    }

    private static double Distance(Coordinate3 a, Coordinate3 b) => Read(a).Subtract(Read(b)).Length;
    private static Vector3d Read(Coordinate3 p) => new(p.X, p.Y, p.Z);
    private static Coordinate3 Write(Vector3d v) => new(v.X, v.Y, v.Z);
    private static double[] Values(Coordinate3 p) => [p.X, p.Y, p.Z];
    private static double Flag(bool value) => value ? 1 : 0;
    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_editing", "TEDTOOLKIT_FORM_EDITING_REFERENCE");
}
