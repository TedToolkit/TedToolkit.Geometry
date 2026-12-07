namespace TedToolkit.Geometry.Tests;

internal sealed class KrawczykRootSolverTests
{
    [Test]
    public async Task Should_enclose_the_positive_root_of_two_with_a_proved_region()
    {
        var center = new double[1];
        var inverse = new double[1];
        var root = new RoundedInterval[1];
        var box = new RoundedInterval[1];
        var found = KrawczykRootSolver.TryFindCenter([1.25], LinearizeSquare, center, inverse);
        await Assert.That(found).IsTrue();
        var proved = KrawczykRootSolver.TryCertify(center, inverse, EncloseSquare, EncloseSquareDerivative, root, box);
        await Assert.That(proved).IsTrue();
        await Assert.That(root[0].Low * root[0].Low).IsLessThan(2);
        await Assert.That(root[0].High * root[0].High).IsGreaterThan(2);
        await Assert.That(root[0].High - root[0].Low).IsLessThan(1e-10);
        await Assert.That(KrawczykRootSolver.IsStrictlyInside(root, box)).IsTrue();
    }

    [Test]
    public async Task Should_prove_the_interval_from_two_to_three_cannot_hold_the_root()
    {
        double[] center = [2.5];
        double[] inverse = [.2];
        RoundedInterval[] region = [new(2, 3)];
        RoundedInterval[] derivative = [new(4, 6)];
        var contraction = new RoundedInterval[1];
        var image = new RoundedInterval[1];
        var norm = KrawczykRootSolver.GetContraction(inverse, derivative, 1, contraction);
        KrawczykRootSolver.ComputeImage(center, inverse, [4.25], contraction, region, image);

        await Assert.That(contraction[0].Low).IsEqualTo(-.2).Within(1e-12);
        await Assert.That(contraction[0].High).IsEqualTo(.2).Within(1e-12);
        await Assert.That(norm).IsEqualTo(.2).Within(1e-12);
        await Assert.That(image[0].Low).IsEqualTo(1.55).Within(1e-12);
        await Assert.That(image[0].High).IsEqualTo(1.75).Within(1e-12);
        await Assert.That(image[0].High).IsLessThan(region[0].Low);
    }

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_refuse_newton_when_the_jacobian_is_singular(int order)
    {
        var found = KrawczykRootSolver.TryFindCenter(new double[order], LinearizeSingular,
            new double[order], new double[order * order]);
        await Assert.That(found).IsFalse();
    }

    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_preserve_row_orientation_in_a_coupled_system(int order)
    {
        var center = new double[order];
        var inverse = new double[order * order];
        var box = new RoundedInterval[order];
        var root = new RoundedInterval[order];
        var found = KrawczykRootSolver.TryFindCenter(new double[order], LinearizeCoupled, center, inverse);
        await Assert.That(found).IsTrue();
        var proved = KrawczykRootSolver.TryCertify(center, inverse, EncloseCoupled, EncloseCoupledJacobian, root, box);
        await Assert.That(proved).IsTrue();
        for (var k = 0; k < order; k++)
        {
            var expected = k + 1d;
            await Assert.That(center[k]).IsEqualTo(expected).Within(1e-13);
            await Assert.That(root[k].Low).IsLessThanOrEqualTo(expected);
            await Assert.That(root[k].High).IsGreaterThanOrEqualTo(expected);
        }
    }

    [Test]
    public async Task Should_use_a_weighted_contraction_for_a_thin_proof_region()
    {
        var region = new RoundedInterval[2];
        var root = new RoundedInterval[2];
        var proved = KrawczykRootSolver.TryCertify([0, 1000], [1, 0, 0, 1], (_, values) =>
        {
            values.Clear();
            return true;
        }, (_, jacobian) =>
        {
            jacobian[0] = 1;
            jacobian[1] = 0;
            jacobian[2] = -2;
            jacobian[3] = 1;
            return true;
        }, root, region);
        await Assert.That(proved).IsTrue();
        await Assert.That(KrawczykRootSolver.IsStrictlyInside(root, region)).IsTrue();
        await Assert.That(root[1].Low).IsLessThanOrEqualTo(1000);
        await Assert.That(root[1].High).IsGreaterThanOrEqualTo(1000);
    }

    [Test]
    public async Task Should_refuse_an_undefined_enclosure_or_an_unproved_root()
    {
        var region = new RoundedInterval[1];
        var root = new RoundedInterval[1];
        var refused = KrawczykRootSolver.TryCertify([1.4], [.35], EncloseSquare,
            (_, _) => false, root, region);
        await Assert.That(refused).IsFalse();
        var withoutRoot = KrawczykRootSolver.TryCertify([0], [1], (_, values) =>
        {
            values[0] = 1;
            return true;
        }, (_, derivatives) =>
        {
            derivatives[0] = 0;
            return true;
        }, root, region);
        await Assert.That(withoutRoot).IsFalse();
    }

    private static bool LinearizeSquare(ReadOnlySpan<double> point, Span<double> values, Span<double> jacobian)
    {
        values[0] = point[0] * point[0] - 2;
        jacobian[0] = 2 * point[0];
        return true;
    }

    private static bool EncloseSquare(ReadOnlySpan<RoundedInterval> point, Span<RoundedInterval> values)
    {
        values[0] = point[0].Square() - 2;
        return true;
    }

    private static bool EncloseSquareDerivative(ReadOnlySpan<RoundedInterval> box, Span<RoundedInterval> jacobian)
    {
        jacobian[0] = 2 * box[0];
        return true;
    }

    private static bool LinearizeSingular(ReadOnlySpan<double> point, Span<double> values, Span<double> jacobian)
    {
        var sum = 0d;
        foreach (var coordinate in point)
            sum += coordinate;
        for (var i = 0; i < point.Length; i++)
        {
            values[i] = (i + 1) * (sum - 1);
            jacobian.Slice(i * point.Length, point.Length).Fill(i + 1);
        }
        return true;
    }

    private static bool LinearizeCoupled(ReadOnlySpan<double> point, Span<double> values, Span<double> jacobian)
    {
        jacobian.Clear();
        for (var row = 0; row < point.Length; row++)
        {
            var next = (row + 1) % point.Length;
            values[row] = 3 * (point[row] - row - 1) + point[next] - next - 1;
            jacobian[row * point.Length + row] = 3;
            jacobian[row * point.Length + next] = 1;
        }
        return true;
    }

    private static bool EncloseCoupled(ReadOnlySpan<RoundedInterval> point, Span<RoundedInterval> values)
    {
        for (var row = 0; row < point.Length; row++)
        {
            var next = (row + 1) % point.Length;
            values[row] = 3 * (point[row] - (row + 1)) + point[next] - (next + 1);
        }
        return true;
    }

    private static bool EncloseCoupledJacobian(ReadOnlySpan<RoundedInterval> box, Span<RoundedInterval> jacobian)
    {
        jacobian.Clear();
        for (var row = 0; row < box.Length; row++)
        {
            jacobian[row * box.Length + row] = 3;
            jacobian[row * box.Length + (row + 1) % box.Length] = 1;
        }
        return true;
    }
}
