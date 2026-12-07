namespace TedToolkit.Geometry.Tests;

internal sealed class Vector2dTests
{
    [Test]
    public async Task Should_use_the_native_component_tolerances()
    {
        var observations = await SolidCoreReference.ReadObservations("vector2d", "TEDTOOLKIT_VECTOR2D_REFERENCE");
        var comparisons = observations["comparison"];
        var vector = Vector2d.FromXY(new(1, 2, 7));
        await Assert.That(vector).IsEqualTo(new(1, 2));
        var close = new Vector2d(1 + 1e-13, 2);
        var far = new Vector2d(1 + 1e-10, 2);
        var nan = new Vector2d(double.NaN, 0);
        await Assert.That(vector == close).IsFalse();
        await Assert.That(vector.ApproximatelyEquals(close)).IsEqualTo(comparisons[0] == 1);
        await Assert.That(vector.IsOutsideRelativeTolerance(close)).IsEqualTo(comparisons[1] == 1);
        await Assert.That(vector.ApproximatelyEquals(far)).IsEqualTo(comparisons[2] == 1);
        await Assert.That(vector.IsOutsideRelativeTolerance(far)).IsEqualTo(comparisons[3] == 1);
        await Assert.That(vector.ApproximatelyEquals(nan)).IsEqualTo(comparisons[4] == 1);
        await Assert.That(vector.IsOutsideRelativeTolerance(nan)).IsEqualTo(comparisons[5] == 1);
        var direction = new Vector2d(1, 0);
        await Assert.That(direction.IsNearZero(1)).IsEqualTo(comparisons[6] == 1);
        await Assert.That(direction.IsNearZero(1.5)).IsEqualTo(comparisons[7] == 1);

        var division = observations["division"];
        await Assert.That(vector.DivideWithTolerance(1e-13)).IsEqualTo(new(division[0], division[1]));
        await Assert.That(vector.DivideWithTolerance(-2)).IsEqualTo(new(division[2], division[3]));
        await Assert.That(vector.DivideWithTolerance(2e-12)).IsEqualTo(new(division[4], division[5]));
        var zeroDividedByZero = default(Vector2d).DivideWithTolerance(0);
        await Assert.That(double.IsNaN(zeroDividedByZero.X)).IsEqualTo(division[6] == 1);
        await Assert.That(double.IsNaN(zeroDividedByZero.Y)).IsEqualTo(division[7] == 1);
    }

    [Test]
    public async Task Should_compute_planar_point_distances_like_solidcore()
    {
        var observations = await SolidCoreReference.ReadObservations("vector2d", "TEDTOOLKIT_VECTOR2D_REFERENCE");
        var expected = observations["distance"];
        var first = new Point2d(5, 1);
        var second = new Point2d(1, 4);
        await Assert.That(first.OffsetFrom(second)).IsEqualTo(new(4, -3));
        await Assert.That(first.DistanceTo(second)).IsEqualTo(expected[0]);
        await Assert.That(first.DistanceSquaredTo(second)).IsEqualTo(expected[1]);
        await Assert.That(first.IsWithinDistanceOf(second, 5)).IsEqualTo(expected[2] == 1);
        await Assert.That(first.IsWithinDistanceOf(second, 4.999999)).IsEqualTo(expected[3] == 1);
        await Assert.That(first.IsWithinDistanceOf(first, -1)).IsEqualTo(expected[4] == 1);
        await Assert.That(first.IsWithinDistanceOf(new(double.NaN, 1), 5)).IsFalse();
        await Assert.That(default(Point2d).IsWithinDistanceOf(new(1e200, 1e200), 1.1e200)).IsFalse();
    }

    [Test]
    public async Task Should_compute_planar_vector_arithmetic_like_solidcore()
    {
        var observations = await SolidCoreReference.ReadObservations("vector2d", "TEDTOOLKIT_VECTOR2D_REFERENCE");
        var expected = observations["arithmetic"];
        var vector = new Vector2d(3, 4);
        var rotated = vector.Rotate(Math.PI / 2);
        await Assert.That(vector.TryUnitize(out var unit)).IsTrue();
        await Assert.That(vector.LengthSquared).IsEqualTo(expected[0]);
        await Assert.That(vector.Length).IsEqualTo(expected[1]);
        await Assert.That(vector.MaximumMagnitude).IsEqualTo(expected[2]);
        await Assert.That(vector.SwapXY()).IsEqualTo(new(expected[3], expected[4]));
        await Assert.That(rotated.X).IsEqualTo(expected[5]).Within(1e-15);
        await Assert.That(rotated.Y).IsEqualTo(expected[6]).Within(1e-15);
        await Assert.That(unit).IsEqualTo(new(expected[7], expected[8]));
        await Assert.That(vector[0]).IsEqualTo(vector.X);
        await Assert.That(vector[1]).IsEqualTo(vector.Y);
        await Assert.That(() => vector[-1]).Throws<ArgumentOutOfRangeException>();
        await Assert.That(vector.Dot(rotated)).IsEqualTo(0).Within(5e-15);
        await Assert.That(vector.Cross(rotated)).IsEqualTo(vector.LengthSquared);
        await Assert.That(vector + -vector).IsEqualTo(default(Vector2d));
        await Assert.That(2 * vector - vector).IsEqualTo(vector);
    }

    [Test]
    [Arguments("ordinary", 1, 4, 5, 1)]
    [Arguments("orthogonal", 0, 2, 1, 0)]
    [Arguments("opposed", 1, 0, -1, 0)]
    [Arguments("snap-aligned", 1, 0, 1, -1e-13)]
    [Arguments("snap-opposed", 1, 0, -1, -1e-13)]
    [Arguments("tiny", 1, 0, 1e-13, 0)]
    [Arguments("threshold", 1, 0, 1e-12, 0)]
    public async Task Should_compute_planar_angles_with_the_solidcore_direction_rules(string name, double ax, double ay, double bx, double by)
    {
        var observations = await SolidCoreReference.ReadObservations("vector2d", "TEDTOOLKIT_VECTOR2D_REFERENCE");
        var expected = observations[name];
        var from = new Vector2d(ax, ay);
        var to = new Vector2d(bx, by);
        await Assert.That(from.TryGetCounterClockwiseAngleTo(to, out var signed)).IsEqualTo(expected[0] == 1);
        await Assert.That(from.TryGetAngleTo(to, out var unsigned)).IsEqualTo(expected[0] == 1);
        await Assert.That(signed).IsEqualTo(expected[1]).Within(1e-15);
        await Assert.That(unsigned).IsEqualTo(expected[2]).Within(1e-15);
        await Assert.That(to.TryUnitize(out _)).IsEqualTo(expected[3] == 1);
    }
}
