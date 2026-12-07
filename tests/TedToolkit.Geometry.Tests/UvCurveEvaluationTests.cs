using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class UvCurveEvaluationTests
{
    [Test]
    [Arguments("broken-polynomial")]
    [Arguments("rational")]
    [Arguments("singular-weight")]
    [Arguments("unclamped")]
    public async Task Should_match_native_uv_evaluation_before_and_after_record_exchange(string key)
    {
        var (source, parameters) = MakeCase(key);
        var record = UvCurveConverter.ToRecord(source);
        var reopened = UvCurveConverter.ToKernel(JsonSerializer.Deserialize<UvCurveRecord>(JsonSerializer.Serialize(record))!);
        var expected = (await ReadNative())[key];
        foreach (var curve in new[] { source, reopened })
        {
            await Assert.That(curve.DomainStart).IsEqualTo(expected[0]);
            await Assert.That(curve.DomainEnd).IsEqualTo(expected[1]);
            for (var i = 0; i < parameters.Length; i++)
            {
                var start = 2 + 3 * i;
                var accepted = curve.TryEvaluate(parameters[i], out var point);
                await Assert.That(accepted).IsEqualTo(expected[start] == 1).Because($"parameter {parameters[i]}");
                await Assert.That(point.X).IsEqualTo(expected[start + 1]).Within(1e-12);
                await Assert.That(point.Y).IsEqualTo(expected[start + 2]).Within(1e-12);
            }
        }
    }

    [Test]
    public async Task Should_expose_both_break_limits_and_validate_curve_structure_and_side()
    {
        var (curve, _) = MakeCase("broken-polynomial");
        await Assert.That(curve.TryEvaluate(.5, out var left, SplineKnotSide.Left)).IsTrue();
        await Assert.That(left).IsEqualTo(new Point2d(1, 2));
        await Assert.That(curve.TryEvaluate(.5, out var right)).IsTrue();
        await Assert.That(right).IsEqualTo(new Point2d(5, -1));
        await Assert.That(() => curve.TryEvaluate(.5, out _, (SplineKnotSide)99)).Throws<ArgumentOutOfRangeException>();

        var native = await ReadNative();
        await Assert.That(native["malformed"].Single()).IsEqualTo(0d);
        Action build = () => UvCurveConverter.ToKernel(new SplineCurve2dRecord(3, [new(1, 0), new(2, 2)], [0, 1, 2, 3, 4, 5]));
        await Assert.That(build).Throws<ArgumentException>();
    }

    private static (ICurve2d Curve, double[] Parameters) MakeCase(string key) => key switch
    {
        "broken-polynomial" => (new BSplineCurve2d(1, [default, new(1, 2), new(5, -1), new(6, 3)],
            [0, 0, .5, .5, 1, 1]), [-.125, 0, .25, .5, .75, 1, 1.125, double.NaN]),
        "rational" => (new HomogeneousBSplineCurve2d(2, [new(new(1, 2), 1), new(new(1.5, -2), -.2), new(new(2, -3), 1)],
            [-2, -2, -2, 3, 3, 3]), [-2, -1, .5, 2, 3, 4]),
        "singular-weight" => (new HomogeneousBSplineCurve2d(1, [new(new(1, 2), 1), new(new(2, -1), -1)],
            [0, 0, 2, 2]), [0, .75, 1, 1.25, 2, double.PositiveInfinity]),
        "unclamped" => (new BSplineCurve2d(2, [default, new(1, 2), new(2, -1), new(6, 3)],
            [-1, 0, 0, 1, 2, 2, 3]), [-1.125, -1, 0, .5, 1, 1.5, 2, 3, 3.125]),
        _ => throw new ArgumentOutOfRangeException(nameof(key)),
    };

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("uv_curve_evaluation", "TEDTOOLKIT_UV_CURVE_EVALUATION_REFERENCE");
}
