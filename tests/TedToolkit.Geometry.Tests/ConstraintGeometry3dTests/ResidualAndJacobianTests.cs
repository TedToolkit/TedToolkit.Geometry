using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.ConstraintGeometry3dTests;

internal sealed class ResidualAndJacobianTests
{
    /// <summary>Matches the pinned native residuals and every local derivative coordinate in both scalar modes.</summary>
    [Test]
    [Arguments("line")]
    [Arguments("malformed-operands")]
    [Arguments("collapsed-line")]
    [Arguments("translation-invariant-line")]
    [Arguments("circle")]
    [Arguments("collinear-circle")]
    [Arguments("plane-distance")]
    [Arguments("plane-angle")]
    [Arguments("reversed-angle")]
    [Arguments("right-angle")]
    [Arguments("collapsed-angle")]
    [Arguments("radius")]
    [Arguments("equal-radius")]
    [Arguments("size-as-weight")]
    public async Task Should_match_the_residuals_and_Jacobian(string scenario)
    {
        var native = SpatialConstraintReference.Residuals[scenario];
        var actual = ReadResiduals<ConstraintDual>(scenario, Variable);
        var plain = ReadResiduals<ConstraintReal>(scenario, (point, _) => ConstraintVector3d<ConstraintReal>.Constant(point));
        await Assert.That(actual.Length).IsEqualTo(native.Length);
        await Assert.That(plain.Length).IsEqualTo(native.Length);
        for (var row = 0; row < actual.Length; row++)
        {
            await SpatialConstraintReference.Match(actual[row].Value, native[row][0]);
            await SpatialConstraintReference.Match(plain[row].Value, native[row][0]);
            for (var column = 0; column < ConstraintDual.DerivativeCount; column++)
                await SpatialConstraintReference.Match(actual[row].GetDerivative(column), native[row][column + 1]);
        }
    }

    /// <summary>Keeps the same derivative columns when a point is used twice and gives a fixed point zero derivatives.</summary>
    [Test]
    public async Task Should_respect_the_caller_assignment_of_unknowns()
    {
        var variable = Variable(new(4, 5, 6), 1);
        var fixedPoint = ConstraintVector3d<ConstraintDual>.Constant(new Point3d(1, 2, 3));
        var residuals = new ConstraintDual[3];
        var line = ConstraintGeometry3d.PointOnLine(variable, variable, fixedPoint);
        line.CopyTo(residuals);
        foreach (var row in residuals)
        {
            await Assert.That(row.Value).IsEqualTo(0d);
            for (var column = 0; column < ConstraintDual.DerivativeCount; column++)
                await Assert.That(row.GetDerivative(column)).IsEqualTo(0d);
        }

        (variable - fixedPoint).CopyTo(residuals);
        var derivatives = new double[ConstraintDual.DerivativeCount + 1];
        derivatives[^1] = 12;
        for (var row = 0; row < residuals.Length; row++)
        {
            await Assert.That(residuals[row].Value).IsEqualTo(3d);
            residuals[row].CopyDerivatives(derivatives);
            for (var column = 0; column < ConstraintDual.DerivativeCount; column++)
                await Assert.That(derivatives[column]).IsEqualTo(column == 3 + row ? 1d : 0d);
            await Assert.That(derivatives[^1]).IsEqualTo(12d);
        }
    }

    private static ConstraintVector3d<ConstraintDual> Variable(Point3d point, int order) =>
        new(ConstraintDual.Variable(point.X, 3 * order), ConstraintDual.Variable(point.Y, 3 * order + 1),
            ConstraintDual.Variable(point.Z, 3 * order + 2));

    private static T[] ReadResiduals<T>(string scenario, Func<Point3d, int, ConstraintVector3d<T>> make)
        where T : struct, IConstraintScalar<T>
    {
        var a = make(default, 1);
        var b = make(new(2, 0, 0), 2);
        var c = make(new(0, 2, 0), 3);
        var p = make(new(1, 1, 0), 0);
        var normal = make(new(0, 0, 1), 4);
        return scenario switch
        {
            "line" => CurveRows(p, a, b),
            "malformed-operands" => CurveRows(p, a),
            "collapsed-line" => CurveRows(p, a, make(default, 2)),
            "translation-invariant-line" => CurveRows(make(new(1e10 + 1, -1e10 + 1, 1e10), 0),
                make(new(1e10, -1e10, 1e10), 1), make(new(1e10 + 2, -1e10, 1e10), 2)),
            "circle" => CurveRows(make(new(2, 2, .3), 0), a, b, c),
            "collinear-circle" => CurveRows(p, a, b, make(new(4, 0, 0), 3)),
            "plane-distance" => [ConstraintGeometry3d.PlaneDistance(make(new(1, 3, 2), 0), a, normal)],
            "plane-angle" => AngleRows(make(new(1, 0, 1), 2), .2),
            "reversed-angle" => AngleRows(make(new(1, 0, -1), 2), .2, reversed: true),
            "right-angle" => AngleRows(make(new(0, 0, 2), 2), Math.PI / 2),
            "collapsed-angle" => AngleRows(make(default, 2), .2),
            "size-as-weight" => [ConstraintGeometry3d.Size(b - a, c - a)],
            "radius" => [Radius(default, new(2, 0, 0), new(0, 2, 0), 0)],
            "equal-radius" => [Radius(default, new(2, 0, 0), new(0, 2, 0), 0) -
                               Radius(new(3, -4, 2), new(5, -4, 2), new(3, -2, 2), 3)],
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };

        static T[] CurveRows(ConstraintVector3d<T> point, params ConstraintVector3d<T>[] operands)
        {
            var values = new T[3];
            var count = ConstraintOperations.WritePointOnCurveResiduals(point, operands, values);
            return values[..count];
        }

        T[] AngleRows(ConstraintVector3d<T> end, double angle, bool reversed = false)
        {
            var values = new T[3];
            var count = ConstraintGeometry3d.WritePlaneAngleResiduals(a, end, normal, reversed, angle, values);
            return values[..count];
        }

        T Radius(Point3d first, Point3d second, Point3d third, int order) =>
            ConstraintGeometry3d.Circumradius(make(first, order), make(second, order + 1), make(third, order + 2));
    }
}
