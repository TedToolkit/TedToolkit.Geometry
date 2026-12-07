using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class InterpolateEditPointsTests
{
    private static readonly Coordinate3[] Profile = [new(0, 0, 9), new(0, 2.5, 8.8), new(0, 5.2, 8), new(0, 7.6, 6.4), new(0, 8.8, 4.2)];
    private static readonly Vector3d Start = new(0, 3, 0);
    private static readonly Vector3d End = new(0, 0, -4);

    /// <summary>Checks the interpolated controls, parameters, and endpoint derivatives for the specified conditions.</summary>
    [Test]
    [Arguments("linear", 1, false, false)]
    [Arguments("cubic", 3, false, false)]
    [Arguments("start", 3, true, false)]
    [Arguments("end", 2, false, true)]
    [Arguments("both", 3, true, true)]
    [Arguments("two", 3, true, true)]
    public async Task Should_match_native_edit_point_interpolation(string name, int degree, bool holdStart, bool holdEnd)
    {
        var points = name == "two" ? Profile[..2] : Profile;
        var (curve, bound) = CurveOperations.InterpolateEditPoints(points, degree, holdStart ? Start : null, holdEnd ? End : null);
        var expected = (await EditPointFitReference.Read())[$"editpoints-{name}"];
        await CompareFit(points, curve, bound, expected);
        var spline = (BSplineCurve)CurveConverter.ToKernel(curve);
        var length = points.Zip(points.Skip(1), (a, b) => new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z).Length).Sum();
        if (holdStart)
            await Assert.That(spline.EvaluateWithDerivative(0).Derivative.Subtract(new(0, length, 0)).Length).IsLessThan(1e-12);
        if (holdEnd)
            await Assert.That(spline.EvaluateWithDerivative(1).Derivative.Subtract(new(0, 0, -length)).Length).IsLessThan(1e-12);
    }

    /// <summary>Checks the chosen direction and the free fallback when the samples lie on the endpoint plane.</summary>
    [Test]
    [Arguments("both", 3)]
    [Arguments("free", 1)]
    [Arguments("skip", 2)]
    public async Task Should_hold_only_the_planes_supported_by_the_sample_order(string name, int degree)
    {
        Coordinate3[] points = name == "skip" ? [default, new(1, 0, 1e-6), new(2, 0, -1)] : Profile;
        (Coordinate3 Start, Coordinate3? End) normals = name switch
        {
            "both" => (new(0, -2, 0), new(0, 0, 4)),
            "free" => (new(1, 0, 0), new(-7, 0, 0)),
            _ => (new(0, 0, 1), null),
        };
        var fit = CurveOperations.InterpolateEditPointsSquareToPlanes(points, degree, normals.Start, normals.End);
        var expected = (await EditPointFitReference.Read())[$"editplanes-{name}"];
        await Assert.That(fit.StartDirection).IsEqualTo(ReadDirection(expected, 0));
        await Assert.That(fit.EndDirection).IsEqualTo(ReadDirection(expected, 4));
        await CompareFit(points, fit.Curve, fit.DeviationBound, expected[8..]);

        static Vector3d? ReadDirection(double[] values, int i) => values[i] == 0 ? null : new(values[i + 1], values[i + 2], values[i + 3]);
    }

    /// <summary>Checks rejection of invalid degrees, coincident samples, and degenerate endpoint conditions.</summary>
    [Test]
    public async Task Should_refuse_inputs_rejected_by_the_native_fit()
    {
        await Assert.That((await EditPointFitReference.Read())["editpoints-invalid"].All(value => value == 1)).IsTrue();
        Action duplicate = () => CurveOperations.InterpolateEditPoints([Profile[0], Profile[0], Profile[1]], 2);
        Action degree = () => CurveOperations.InterpolateEditPoints(Profile, Profile.Length);
        Action linearDirection = () => CurveOperations.InterpolateEditPoints(Profile, 1, Start);
        Action zeroDirection = () => CurveOperations.InterpolateEditPoints(Profile, 3, new Vector3d());
        Action zeroNormal = () => CurveOperations.InterpolateEditPointsSquareToPlanes(Profile, 3, new Coordinate3());
        Action singularSpacings = () => CurveOperations.InterpolateEditPoints([default, new(1e-14, 0, 0), new(2e-14, 0, 0)], 2);
        await Assert.That(duplicate).Throws<ArgumentException>();
        await Assert.That(degree).Throws<ArgumentOutOfRangeException>();
        await Assert.That(linearDirection).Throws<ArgumentException>();
        await Assert.That(zeroDirection).Throws<ArgumentException>();
        await Assert.That(zeroNormal).Throws<ArgumentException>();
        await Assert.That(singularSpacings).Throws<ArithmeticException>();
    }

    private static async Task CompareFit(Coordinate3[] samples, SplineCurveRecord curve, double bound, double[] expected)
    {
        await Assert.That(bound).IsEqualTo(expected[0]).Within(2e-13);
        await Assert.That(samples.Length).IsEqualTo((int)expected[1]);
        await EditPointFitReference.CheckRecord(curve, expected[(2 + samples.Length)..]);
        var spline = CurveConverter.ToKernel(curve);
        for (var i = 0; i < samples.Length; i++)
        {
            var point = samples[i];
            var miss = spline.Evaluate(expected[i + 2]).OffsetFrom(new(point.X, point.Y, point.Z)).Length;
            await Assert.That(miss).IsLessThanOrEqualTo(bound);
        }
    }
}

internal static class EditPointFitReference
{
    internal static Task<IReadOnlyDictionary<string, double[]>> Read() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");

    internal static async Task CheckRecord(SplineCurveRecord curve, double[] expected)
    {
        double[] actual = [curve.Knots.Length, curve.Controls.Length, .. curve.Knots, .. curve.Controls.SelectMany(p => new[] { p.X, p.Y, p.Z })];
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-12).Because($"spline record field {i}");
    }
}
