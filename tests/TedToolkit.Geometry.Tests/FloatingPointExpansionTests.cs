namespace TedToolkit.Geometry.Tests;

internal sealed class FloatingPointExpansionTests
{
    [Test]
    public async Task Should_keep_terms_lost_by_rounded_arithmetic_like_solidcore()
    {
        var native = await Native();
        await Check(FloatingPointExpansion.Subtract(FloatingPointExpansion.Add([.1], [.2]), [.3]), native["decimal-cancel"]);
        await Check(FloatingPointExpansion.Subtract(FloatingPointExpansion.Add([1e16], [1]), [1e16]), native["lost-unit"]);
        await Assert.That(FloatingPointExpansion.TryProduct(3, .1, out var first)).IsTrue();
        await Assert.That(FloatingPointExpansion.TryProduct(.1, 3, out var second)).IsTrue();
        await Check(FloatingPointExpansion.Subtract(first, second), native["commuted-product"]);
        await Assert.That(FloatingPointExpansion.TryScale(first, 2.5, out var scaled)).IsTrue();
        await Check(scaled!, native["scaled"]);
        await Assert.That(FloatingPointExpansion.TryDot(new(1e16, 1, 1e16), new(1, 1, -1), out var dot)).IsTrue();
        await Check(dot!, native["dot"]);
    }

    [Test]
    public async Task Should_preserve_the_sign_of_nearly_dependent_vectors_like_solidcore()
    {
        var native = await Native();
        var a = new Vector3d(.1, .7, .3);
        var b = new Vector3d(.9, .2, .4);
        var close = a with { Z = Math.BitIncrement(a.Z) };
        await Assert.That(FloatingPointExpansion.TryCross(a, b, out var cross)).IsTrue();
        await Check(cross.X, native["cross-x"]);
        await Check(cross.Y, native["cross-y"]);
        await Check(cross.Z, native["cross-z"]);
        await Assert.That(FloatingPointExpansion.TryDeterminant(a, b, a, out var zero)).IsTrue();
        await Assert.That(FloatingPointExpansion.TryDeterminant(a, b, close, out var nonzero)).IsTrue();
        await Check(zero!, native["dependent"]);
        await Check(nonzero!, native["near-dependent"]);
        await Assert.That(ExactVectorAlignment.IsCoplanar(a, b, a)).IsTrue();
        await Assert.That(ExactVectorAlignment.IsCoplanar(a, b, close)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_out_of_range_products_and_keep_exact_geometry_fallback()
    {
        var native = await Native();
        var threshold = Math.ScaleB(1, -484);
        await Assert.That(FloatingPointExpansion.TryProduct(threshold, threshold, out var exact)).IsTrue();
        await Check(exact!, native["lowest-product"]);
        (double A, double B)[] inputs =
        [
            (1e-200, 1e-200), (1e-160, 1e-160), (1e-310, 1), (1, -double.Epsilon),
            (double.MaxValue, 2), (double.NaN, 1), (0, double.PositiveInfinity), (0, 1e-310), (1e-140, 1e-140),
        ];
        var expected = native["range"];
        for (var i = 0; i < inputs.Length; i++)
            await Assert.That(FloatingPointExpansion.TryProduct(inputs[i].A, inputs[i].B, out _)).IsEqualTo(expected[i] == 1);

        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1e-310);
        await Assert.That(FloatingPointExpansion.TryDeterminant(x, y, z, out _)).IsEqualTo(expected[^1] == 1);
        await Assert.That(ExactVectorAlignment.IsCoplanar(x, y, z)).IsFalse();
        await Assert.That(ExactVectorAlignment.IsCoplanar(x, y, new(-1e-310, 0, 0))).IsTrue();
        await Assert.That(ExactVectorAlignment.IsParallel(new(1e-310, 0, 0), new(1e-310, 1e-310, 0))).IsFalse();
        var huge = new Vector3d(double.MaxValue, double.MaxValue, 0);
        await Assert.That(ExactVectorAlignment.IsParallel(huge, huge)).IsTrue();
    }

    private static async Task Check(double[] terms, double[] expected)
    {
        await Assert.That(terms.SequenceEqual(expected.Skip(3))).IsTrue();
        await Assert.That(FloatingPointExpansion.IsZero(terms)).IsEqualTo(expected[0] == 1);
        await Assert.That(FloatingPointExpansion.Sign(terms)).IsEqualTo((int)expected[1]);
        await Assert.That(FloatingPointExpansion.Estimate(terms)).IsEqualTo(expected[2]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("floating_expansion", "TEDTOOLKIT_FLOATING_EXPANSION_REFERENCE");
}
