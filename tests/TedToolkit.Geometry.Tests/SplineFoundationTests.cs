namespace TedToolkit.Geometry.Tests;

internal sealed class SplineFoundationTests
{
    private static readonly double[] RepeatedKnots = [0, 0, 0, 0, .4, .4, .4, 1, 1, 1, 1];

    [Test]
    [Arguments("linear", 1, 1)]
    [Arguments("asymmetric", 3, 2)]
    [Arguments("multiple", 3, 3)]
    public async Task Should_match_pinned_basis_extrema(string scenario, int degree, int index)
    {
        double[] knots = scenario switch
        {
            "linear" => [0, 0, .3, 1, 1],
            "asymmetric" => [0, 0, 0, 0, .23, .61, 1, 1, 1, 1],
            _ => RepeatedKnots,
        };
        var row = (await LoftCircleMatchingTests.ReadNative())["basis-extrema-" + scenario];
        var minimum = new double[degree + 1];
        var maximum = new double[degree + 1];
        SplineBasis.ReadSpanExtrema(knots, degree, index, minimum, maximum);
        await Assert.That(SplineBasis.MaximumValue(knots, degree, index)).IsEqualTo(row[0]).Within(2e-11);
        for (var i = 0; i <= degree; i++)
        {
            await Assert.That(minimum[i]).IsEqualTo(row[2 + i]).Within(2e-11);
            await Assert.That(maximum[i]).IsEqualTo(row[3 + degree + i]).Within(2e-11);
        }

        var basis = new double[degree + 1];
        var first = SplineBasis.Evaluate(knots, row[1], basis, []);
        await Assert.That(basis[index - first]).IsEqualTo(row[0]).Within(2e-11);
    }

    [Test]
    [Arguments("start", 0, SplineKnotSide.Right)]
    [Arguments("left", .4, SplineKnotSide.Left)]
    [Arguments("right", .4, SplineKnotSide.Right)]
    [Arguments("end", 1, SplineKnotSide.Left)]
    public async Task Should_match_pinned_sided_basis_rows(string scenario, double t, SplineKnotSide side)
    {
        var row = (await LoftCircleMatchingTests.ReadNative())["basis-jet-" + scenario];
        var basis = new double[4];
        var derivatives = new double[4];
        var first = SplineBasis.Evaluate(RepeatedKnots, t, basis, derivatives, side);
        await Assert.That(first).IsEqualTo((int)row[0]);
        for (var i = 0; i < basis.Length; i++)
        {
            await Assert.That(basis[i]).IsEqualTo(row[1 + i]).Within(1e-14);
            await Assert.That(derivatives[i]).IsEqualTo(row[5 + i]).Within(1e-14);
        }
        await Assert.That(basis.Sum()).IsEqualTo(1).Within(1e-15);
        await Assert.That(derivatives.Sum()).IsEqualTo(0).Within(1e-14);
    }

    [Test]
    [Arguments("rational")]
    [Arguments("polynomial")]
    public async Task Should_preserve_affine_curve_form_and_match_pinned_points(string scenario)
    {
        var weights = scenario == "rational" ? new[] { 1, Math.Sqrt(.5), 1 } : [];
        var curve = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], weights);
        var transform = new Transform3d(new(1, 1, 1), new(2, 0, 0), new(0, 3, 0), new Vector3d(0, 0, 1));
        await Assert.That(curve.TryTransformAffineCertified(transform, out var result, out var bound)).IsTrue();
        var image = result ?? throw new InvalidOperationException("A certified affine curve was expected.");
        var row = (await LoftCircleMatchingTests.ReadNative())["affine-spline-" + scenario];
        await Assert.That(image.Degree).IsEqualTo(curve.Degree);
        await Assert.That(image.Knots.SequenceEqual(curve.Knots)).IsTrue();
        await Assert.That(image.Weights.SequenceEqual(curve.Weights)).IsTrue();
        await Assert.That(bound).IsGreaterThan(0);
        await Assert.That(bound).IsLessThan(1e-14);
        await Assert.That(row[0]).IsGreaterThan(0);
        await Assert.That(row[0]).IsLessThan(1e-14);
        for (var i = 0; i <= 16; i++)
        {
            var t = i / 16d;
            var point = image.Evaluate(t);
            var offset = 3 * i + 1;
            var pinned = new Point3d(row[offset], row[offset + 1], row[offset + 2]);
            await Assert.That(point.OffsetFrom(pinned).Length).IsLessThan(2e-14);
            await Assert.That(point.OffsetFrom(transform.Transform(curve.Evaluate(t))).Length).IsLessThan(2e-14);
            if (scenario == "rational")
                await Assert.That(Math.Pow((point.X - 1) / 2, 2) + Math.Pow((point.Y - 1) / 3, 2))
                    .IsEqualTo(1).Within(2e-14);
        }
    }

    [Test]
    public async Task Should_bound_cancellation_and_refuse_invalid_images()
    {
        var curve = new BSplineCurve(1, [new(1e16, 1e16, 0), new(1e16, 1e16, 1)], [0, 0, 1, 1]);
        var cancellation = new Transform3d(new(1, 0, 0), new(1, 0, 0), new(-1, 1, 0), new Vector3d(0, 0, 1));
        await Assert.That(curve.TryTransformAffineCertified(cancellation, out var image, out var bound)).IsTrue();
        await Assert.That(Math.Abs(image!.Evaluate(0).X - 1)).IsLessThanOrEqualTo(bound);
        await Assert.That(curve.TryTransformAffineCertified(Transform3d.Identity, out var identity, out var zero)).IsTrue();
        await Assert.That(ReferenceEquals(identity, curve)).IsTrue();
        await Assert.That(zero).IsEqualTo(0);

        var native = (await LoftCircleMatchingTests.ReadNative())["affine-spline-refusals"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        var singular = new Transform3d(default, new(1, 0, 0), new(0, 1, 0), default(Vector3d));
        await Assert.That(curve.TryTransformAffineCertified(singular, out _, out _)).IsFalse();
        var overflow = new Transform3d(default, new(1e300, 0, 0), new(0, 1e300, 0), new(0, 0, 1e300));
        await Assert.That(curve.TryTransformAffineCertified(overflow, out _, out _)).IsFalse();
        await Assert.That(() => new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1], [1, -1])).Throws<ArgumentException>();
        await Assert.That(() => new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1], [1, 0])).Throws<ArgumentException>();
    }
}
