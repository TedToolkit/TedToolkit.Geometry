namespace TedToolkit.Geometry.Tests;

internal sealed class CurvePathProofTests
{
    /// <summary>Checks continuity classification and upper bounds on the derivatives of polynomial and rational spans.</summary>
    [Test]
    [Arguments("parabola-bounds")]
    [Arguments("rational-bounds")]
    [Arguments("corner-bounds")]
    [Arguments("corner-left-bounds")]
    public async Task Should_bound_derivatives_from_their_control_polygons(string name)
    {
        var expected = (await ReadReference())[name];
        var (curve, range) = name switch
        {
            "parabola-bounds" => (Parabola(), new ParameterInterval(0, 1)),
            "rational-bounds" => (Rational(), new ParameterInterval(0, 1)),
            "corner-bounds" => (Corner(), new ParameterInterval(0, 1)),
            _ => (Corner(), new ParameterInterval(0, .5)),
        };
        await Assert.That(curve.TryGetDerivativeBounds(range, out var speed, out var acceleration)).IsTrue();
        await Assert.That(acceleration.HasValue).IsEqualTo(expected[1] >= 0);
        if (curve.Weights.IsEmpty)
        {
            await Assert.That(speed).IsEqualTo(expected[0]).Within(1e-12);
            if (acceleration is { } upper)
                await Assert.That(upper).IsEqualTo(expected[1]).Within(1e-12);
        }

        for (var i = 0; i <= 24; i++)
        {
            var t = range.Evaluate(i / 24d);
            var jet = curve.EvaluateJet(t, i == 24 ? SplineKnotSide.Left : SplineKnotSide.Right);
            await Assert.That(jet.FirstDerivative.Length).IsLessThanOrEqualTo(speed);
            await Assert.That(jet.FirstDerivative.Length).IsLessThanOrEqualTo(expected[0]);
            if (acceleration is { } upper)
            {
                await Assert.That(jet.SecondDerivative.Length).IsLessThanOrEqualTo(upper);
                await Assert.That(jet.SecondDerivative.Length).IsLessThanOrEqualTo(expected[1]);
            }
        }
    }

    /// <summary>Replays native monotone path certificates and a separated interior with coincident endpoints.</summary>
    [Test]
    public async Task Should_certify_the_matching_paths_and_refuse_a_bulge_between_shared_endpoints()
    {
        var expected = await ReadReference();
        ICurve3d unit = new LineSegment3d(default, new(1, 0, 0));
        ICurve3d reverse = new LineSegment3d(new(1, 0, 0), default);
        var reparameterized = Quadratic(default, default, new(1, 0, 0));
        var bowed = Quadratic(default, new(.5, .1, 0), new(1, 0, 0));
        var corner = Corner();
        var rational = Rational();
        var unitParameters = (0d, 1d);
        foreach (var (name, first, second, parameters, tolerance) in new (string, ICurve3d, ICurve3d, (double, double), double)[]
        {
            ("reverse", unit, reverse, (1, 0), 1e-8),
            ("reparameterized", unit, reparameterized, unitParameters, 1e-2),
            ("bowed", unit, bowed, unitParameters, 1e-2),
            ("corner", corner, corner, unitParameters, .025),
            ("rational", rational, rational, unitParameters, .001),
        })
        {
            var certified = first.CanCertifyPairedPath(unitParameters, second, parameters, tolerance);
            await Assert.That(certified).IsEqualTo(expected[name][0] == 1);
        }
    }

    /// <summary>Checks interval validity, alternate curve representations, and the scale of a derivative enclosure.</summary>
    [Test]
    public async Task Should_refuse_breaks_and_certify_an_equivalent_hermite_representation()
    {
        var unit = new ParameterInterval(0, 1);
        var pair = (0d, 1d);
        var hermite = new HermiteCurve3d(default, new(1, 0, 0), new(1, 1, 0), new(1, 2, 0));
        var parabola = Parabola();
        await Assert.That(hermite.CanCertifyPairedPath(pair, parabola, pair, 1e-3)).IsTrue();
        await Assert.That(hermite.CanCertifyPairedPath((-1, 1), parabola, pair, 1e-3)).IsFalse();
        var arc = new CircularArc3d(new Circle3d(Frame3d.Identity, 1), 0, Math.PI / 2);
        await Assert.That(arc.CanCertifyPairedPath((0, Math.PI / 2), Rational(), pair, 1e-3)).IsTrue();

        var broken = BSplineCurve.FromControlNet(1, [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)],
            [0, 0, .5, .5, 1, 1]);
        await Assert.That(broken.TryGetDerivativeBounds(unit, out _, out _)).IsFalse();
        await Assert.That(broken.CanCertifyPairedPath(pair, broken, pair, 1)).IsFalse();

        var large = Math.ScaleB(1, 600);
        var steep = Quadratic(default, new(large / 2, 0, 0), new(large, large, 0));
        await Assert.That(steep.TryGetDerivativeBounds(unit, out var speed, out var acceleration)).IsTrue();
        await Assert.That(speed / large).IsEqualTo(Math.Sqrt(5)).Within(1e-12);
        await Assert.That(acceleration!.Value / large).IsEqualTo(2).Within(1e-12);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => parabola.CanCertifyPairedPath(pair, parabola, pair, 1, cancellation.Token))
            .Throws<OperationCanceledException>();
    }

    private static BSplineCurve Parabola() => Quadratic(default, new(.5, 0, 0), new(1, 1, 0));

    private static BSplineCurve Quadratic(Point3d start, Point3d middle, Point3d end) =>
        new(2, [start, middle, end], [0, 0, 0, 1, 1, 1]);

    private static BSplineCurve Corner() =>
        new(2, [default, new(.5, 0, 0), new(1, 0, 0), new(1, 1, 0), new(1, 2, 0)], [0, 0, 0, .5, .5, 1, 1, 1]);

    private static BSplineCurve Rational() =>
        new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, 1 / Math.Sqrt(2), 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("curve_path_proofs", "TEDTOOLKIT_CURVE_PATH_PROOFS_REFERENCE");
}
