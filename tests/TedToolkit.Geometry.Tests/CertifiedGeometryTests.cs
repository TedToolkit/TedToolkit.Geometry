namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedGeometryTests
{
    [Test]
    public async Task Should_match_three_way_comparisons_at_rounding_and_tolerance_boundaries()
    {
        var row = (await CurvatureSampleReference.Read())["certified-verdicts"];
        (double Value, double Bound, double Tolerance)[] cases =
        [
            (1, 0, 1), (1, 1e-17, 1), (1, 1e-17, Math.BitIncrement(1)), (1, 1e-17, 2 - Math.BitIncrement(1)),
            (1, .1, 1.2), (1, .1, .8), (1, .1, 1.05), (1, -5, .5), (1, double.NaN, .5),
            (double.NaN, 0, 1), (double.PositiveInfinity, 0, 1), (1, 0, double.NaN),
        ];
        var index = 0;
        foreach (var (value, bound, tolerance) in cases)
        {
            var scalar = new BoundedScalar(value, bound);
            await Assert.That(scalar.AtMost(tolerance)).IsEqualTo((ToleranceVerdict)row[index++]);
            await Assert.That(scalar.Above(tolerance)).IsEqualTo((ToleranceVerdict)row[index++]);
        }
        foreach (var first in Enum.GetValues<ToleranceVerdict>())
            foreach (var second in Enum.GetValues<ToleranceVerdict>())
                await Assert.That(CertifiedGeometry.And(first, second)).IsEqualTo((ToleranceVerdict)row[index++]);
        await Assert.That(index).IsEqualTo(row.Length);
    }

    [Test]
    public async Task Should_match_distance_error_bounds_for_normal_and_underflowing_coordinates()
    {
        var row = (await CurvatureSampleReference.Read())["certified-distance"];
        Point3d[] points = [new(3, 4, 0), new(1e-170, 0, 0), new(1e-160, 1e-160, 0), default];
        for (var i = 0; i < points.Length; i++)
        {
            var distance = CertifiedGeometry.Distance(points[i], default);
            await Compare(distance.Value, row[3 * i]);
            await Compare(distance.ErrorBound, row[3 * i + 1]);
            await Assert.That(distance.Above(0)).IsEqualTo((ToleranceVerdict)row[3 * i + 2]);
        }
        var aboveZero = CertifiedGeometry.Distance(points[2], default);
        await Assert.That(Math.Abs(aboveZero.Value - Math.Sqrt(2) * 1e-160)).IsLessThanOrEqualTo(aboveZero.ErrorBound);
        await Assert.That(CertifiedGeometry.Distance(new(double.MaxValue, 0, 0), default).Above(0)).IsEqualTo(ToleranceVerdict.Undecided);
    }

    [Test]
    public async Task Should_match_vector_and_scaling_error_propagation()
    {
        var row = (await CurvatureSampleReference.Read())["certified-vector-operations"];
        var first = new Vector3d(1, 0, 0);
        var second = new Vector3d(.5, Math.Sqrt(.75), 0);
        var index = 0;
        foreach (var (firstError, secondError) in new[] { (0d, 0d), (1e-12, 2e-12) })
        {
            await CompareScalar(CertifiedGeometry.DotUnitVectors(first, second, firstError, secondError));
            await CompareScalar(CertifiedGeometry.OneMinusDotUnitVectors(first, second, firstError, secondError));
            await CompareScalar(CertifiedGeometry.CrossLengthOfUnitVectors(first, second, firstError, secondError));
        }
        await CompareScalar(CertifiedGeometry.AbsoluteDifference(5, 1));
        await CompareScalar(CertifiedGeometry.Scale(new(-2, .1), 3));
        await CompareScalar(CertifiedGeometry.Scale(new(1e-200, 0), 1e-200));
        await Compare(CertifiedGeometry.UnitComponentError, row[index++]);
        await Compare(CertifiedGeometry.GetUnitComponentError(1e-12, 5), row[index++]);
        await Assert.That(CertifiedGeometry.TryGetUnitDirection(new(3, 4, 0), out var unit)).IsTrue();
        await Compare(unit.X, row[index++]);
        await Compare(unit.Y, row[index++]);
        await Compare(unit.Z, row[index++]);
        await Assert.That(index).IsEqualTo(row.Length);
        await Assert.That(CertifiedGeometry.TryGetUnitDirection(new(1e-13, 0, 0), out _)).IsFalse();
        await Assert.That(CertifiedGeometry.TryGetUnitDirection(new(double.PositiveInfinity, 0, 1), out _)).IsFalse();
        await Assert.That(CertifiedGeometry.DotUnitVectors(first, second, -1, 0).AtMost(100)).IsEqualTo(ToleranceVerdict.Undecided);
        await Assert.That(CertifiedGeometry.Scale(new(1, -1), 0).AtMost(100)).IsEqualTo(ToleranceVerdict.Undecided);

        async Task CompareScalar(BoundedScalar scalar)
        {
            await Compare(scalar.Value, row[index++]);
            await Compare(scalar.ErrorBound, row[index++]);
        }
    }

    private static async Task Compare(double value, double expected) =>
        await Assert.That(value).IsEqualTo(expected).Within(Math.Abs(expected) * 1e-14 + double.Epsilon);
}
