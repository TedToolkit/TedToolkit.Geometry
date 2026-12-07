namespace TedToolkit.Geometry.Tests;

internal sealed class Vector3dTests
{
    [Test]
    [Arguments("ordinary", 1d)]
    [Arguments("tiny", 1e-200)]
    [Arguments("huge", 1e200)]
    [Arguments("smaller", 1e-300)]
    [Arguments("larger", 1e300)]
    public async Task Should_match_native_direction_when_squared_length_loses_range(string name, double scale)
    {
        var native = await Native();
        var row = native[name];
        var vector = new Vector3d(3 * scale, 0, 4 * scale);
        await Assert.That(vector.TryGetLengthAndDirection(out var length, out var unit)).IsTrue();
        await Assert.That(length / scale).IsEqualTo(row[0]).Within(1e-14);
        await Assert.That(unit.Subtract(new(row[1], row[2], row[3])).Length).IsLessThan(1e-15);
        await Assert.That(unit.Length).IsEqualTo(1d).Within(1e-15);
    }

    [Test]
    public async Task Should_preserve_a_finite_direction_when_length_overflows_and_reject_invalid_vectors()
    {
        var native = await Native();
        var row = native["overflow"];
        var oversized = new Vector3d(double.MaxValue, double.MaxValue, 0);
        await Assert.That(oversized.TryGetLengthAndDirection(out var length, out var unit)).IsTrue();
        await Assert.That(double.IsPositiveInfinity(length)).IsEqualTo(row[0] == 1d);
        await Assert.That(unit.Subtract(new(row[1], row[2], row[3])).Length).IsLessThan(1e-15);
        Vector3d[] invalid = [default, new(double.NaN, 0, 1), new(0, double.NegativeInfinity, 1)];
        for (var i = 0; i < invalid.Length; i++)
            await Assert.That(invalid[i].TryGetLengthAndDirection(out _, out _)).IsEqualTo(native["invalid"][i] == 0d);
    }

    [Test]
    [Arguments("first-pivot")]
    [Arguments("second-pivot")]
    [Arguments("equal-pivot")]
    [Arguments("singular")]
    public async Task Should_match_native_linear_equation_pivoting(string name)
    {
        var native = await Native();
        var row = native[name];
        var (first, second) = name switch
        {
            "first-pivot" => (new Vector3d(3, 2, 7), new Vector3d(1, -1, 4)),
            "second-pivot" => (new Vector3d(0, 1, 3), new(4, 5, 23)),
            "equal-pivot" => (new Vector3d(1, 2, 5), new(-1, 2, 3)),
            _ => (new Vector3d(1, 2, 3), new(2, 4, 6)),
        };
        var solved = Vector3d.TrySolveLinearEquations(first, second, out var point);
        await Assert.That(solved).IsEqualTo(row[0] == 1d);
        if (solved)
        {
            await Assert.That(point).IsEqualTo(new Point2d(row[1], row[2]));
            await Assert.That(first.X * point.X + first.Y * point.Y).IsEqualTo(first.Z).Within(1e-14);
            await Assert.That(second.X * point.X + second.Y * point.Y).IsEqualTo(second.Z).Within(1e-14);
        }
    }

    [Test]
    public async Task Should_match_native_cross_product_and_its_derivative()
    {
        var native = await Native();
        var row = native["cross"];
        var a = new Vector3d(2, -1, 3);
        var b = new Vector3d(1, 4, -2);
        var da = new Vector3d(-2, 3, 1);
        var db = new Vector3d(3, 0, -4);
        await Assert.That(a.Length).IsEqualTo(row[0]).Within(1e-14);
        await Assert.That(a.LengthSquared).IsEqualTo(row[1]);
        await Assert.That(a.Dot(b)).IsEqualTo(row[2]);
        await Assert.That(a.Cross(b)).IsEqualTo(new Vector3d(row[3], row[4], row[5]));
        var derivative = a.CrossDerivative(b, da, db);
        await Assert.That(derivative).IsEqualTo(new Vector3d(row[6], row[7], row[8]));
        const double step = 1e-4;
        var before = a.Add(da.Scale(-step)).Cross(b.Add(db.Scale(-step)));
        var after = a.Add(da.Scale(step)).Cross(b.Add(db.Scale(step)));
        await Assert.That(after.Subtract(before).Divide(2 * step).Subtract(derivative).Length).IsLessThan(1e-10);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("vector3d", "TEDTOOLKIT_VECTOR3D_REFERENCE");
}
