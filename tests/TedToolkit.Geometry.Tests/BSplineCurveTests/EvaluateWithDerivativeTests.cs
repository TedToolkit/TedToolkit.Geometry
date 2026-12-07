using static TedToolkit.Geometry.Tests.GeometryAssert;

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class EvaluateWithDerivativeTests
{
    /// <summary>Checks the analytic location and tangent at the midpoint of a rational quarter-circle.</summary>
    [Test]
    [Arguments(1.0)]
    [Arguments(1e-300)]
    [Arguments(1e300)]
    public async Task Should_evaluate_the_quarter_circle_with_uniformly_scaled_weights(double weightScale)
    {
        var diagonal = Math.Sqrt(0.5);
        var curve = new BSplineCurve(
            2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1],
            [weightScale, weightScale * diagonal, weightScale]);

        var (point, derivative) = curve.EvaluateWithDerivative(0.5);

        var component = 2 / (1 + diagonal);
        await Close(point.X, diagonal, "quarter-circle point X");
        await Close(point.Y, diagonal, "quarter-circle point Y");
        await Close(derivative.X, -component, "quarter-circle derivative X");
        await Close(derivative.Y, component, "quarter-circle derivative Y");
        await Assert.That(point.Z).IsEqualTo(0.0);
        await Assert.That(derivative.Z).IsEqualTo(0.0);
    }

    /// <summary>Uses the right span at a corner and the in-domain span at each endpoint.</summary>
    [Test]
    [Arguments(0.0, 4.0, 0.0)]
    [Arguments(0.499, 4.0, 0.0)]
    [Arguments(0.5, 0.0, 4.0)]
    [Arguments(1.0, 0.0, 4.0)]
    public async Task Should_use_the_documented_one_sided_derivative(double parameter, double dx, double dy)
    {
        var curve = new BSplineCurve(
            2, [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(2, 1, 0), new(2, 2, 0)],
            [0, 0, 0, 0.5, 0.5, 1, 1, 1]);

        var (_, derivative) = curve.EvaluateWithDerivative(parameter);

        await Assert.That(derivative).IsEqualTo(new Vector3d(dx, dy, 0));
    }

    /// <summary>Computes the line derivative per unit of the input parameter, even far from the origin.</summary>
    [Test]
    public async Task Should_preserve_the_line_derivative_after_translation()
    {
        const double translation = 1e14;
        var curve = new BSplineCurve(
            1, [new(translation, 2, 3), new(translation + 2, 6, 3)], [-2, -2, 2, 2]);

        var (point, derivative) = curve.EvaluateWithDerivative(1);

        await Assert.That(point).IsEqualTo(new Point3d(translation + 1.5, 5, 3));
        await Assert.That(derivative).IsEqualTo(new Vector3d(0.5, 1, 0));
    }

    /// <summary>Retains a true zero derivative at a stationary endpoint.</summary>
    [Test]
    public async Task Should_return_zero_when_the_curve_is_stationary()
    {
        var curve = new BSplineCurve(2, [new(1, 2, 3), new(1, 2, 3), new(3, 2, 3)], [0, 0, 0, 1, 1, 1]);

        var (point, derivative) = curve.EvaluateWithDerivative(0);

        await Assert.That(point).IsEqualTo(new Point3d(1, 2, 3));
        await Assert.That(derivative).IsEqualTo(default(Vector3d));
    }

}
