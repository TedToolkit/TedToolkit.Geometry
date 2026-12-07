namespace TedToolkit.Geometry.Tests.RationalConic2dTests;

internal sealed class TryInvertPointTests
{
    /// <summary>Checks native inversion on both ellipse halves and on the placed hyperbola.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recover_native_parameters_and_refuse_points_off_the_conic(bool ellipse)
    {
        RationalConic2d curve = ellipse ? new(RationalConicKind.Ellipse, 2, 1, new(-.3, -.4), Math.PI / 6) :
            new RationalConic2d(RationalConicKind.Hyperbola, 1.5, .7, new(.3, -.2), .4);
        var row = (await EvaluateTests.ReadReference())[ellipse ? "ellipse-invert" : "hyperbola-invert"];
        for (var i = 0; i < row.Length; i += 3)
        {
            var point = new Point2d(row[i], row[i + 1]);
            await Assert.That(curve.TryInvertPoint(point, out var parameter)).IsTrue();
            await Assert.That(parameter).IsEqualTo(row[i + 2]).Within(1e-9);
            await Assert.That(point.DistanceTo(curve.Evaluate(parameter))).IsLessThan(1e-9);
        }
        await Assert.That(curve.TryInvertPoint(new(10, 10), out _)).IsFalse();
    }

    /// <summary>Checks implicit coefficients of a rotated hyperbola and their vanishing on the curve.</summary>
    [Test]
    public async Task Should_create_the_placed_implicit_equation()
    {
        var conic = new RationalConic2d(RationalConicKind.Hyperbola, 1.5, .7, new(.3, -.2), .4);
        var equation = conic.GetImplicitEquation();
        var row = (await EvaluateTests.ReadReference())["hyperbola-implicit"];
        double[] coefficients = [equation.XX, equation.XY, equation.YY, equation.X, equation.Y, equation.Constant];
        for (var i = 0; i < coefficients.Length; i++)
            await Assert.That(coefficients[i]).IsEqualTo(row[i]).Within(4e-14);
        foreach (var parameter in new[] { -.5, 0, .3, .8 })
            await Assert.That(Math.Abs(equation.Evaluate(conic.Evaluate(parameter)))).IsLessThan(1e-10);
    }
}
