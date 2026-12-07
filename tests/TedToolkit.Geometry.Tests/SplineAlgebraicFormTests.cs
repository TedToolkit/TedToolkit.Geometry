namespace TedToolkit.Geometry.Tests;

internal sealed class SplineAlgebraicFormTests
{
    private static readonly Point3d Probe = new(.34, .29, .43);

    [Test]
    [Arguments("algebraic-plane", 1)]
    [Arguments("algebraic-cylinder", 2)]
    [Arguments("algebraic-sphere", 2)]
    [Arguments("algebraic-torus", 4)]
    [Arguments("algebraic-paraboloid", 2)]
    [Arguments("algebraic-cubic", 3)]
    [Arguments("algebraic-crease", 2)]
    [Arguments("algebraic-constant", 0)]
    public async Task Should_match_the_pinned_lowest_degree_field_gradient_and_projection(string name, int degree)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(CreateInput(name));
        await Assert.That((int)expected[0]).IsEqualTo(degree);
        await Assert.That(patch.TryFitAlgebraicSupport(out var form)).IsEqualTo(degree > 0);
        if (degree == 0)
        {
            await Assert.That(form).IsNull();
            return;
        }

        await Assert.That(form!.Degree).IsEqualTo(degree);
        await Assert.That(form.MaximumRelativeResidual).IsLessThanOrEqualTo(1e-11);
        await Assert.That(form.MaximumRelativeResidual).IsEqualTo(expected[1]).Within(1e-11);
        await Assert.That(patch.Pieces.Length).IsEqualTo((int)expected[2]);
        var (value, gradient, magnitude) = form.Evaluate(Probe);
        var nativeGradient = new Vector3d(expected[5], expected[6], expected[7]);
        var sign = gradient.Dot(nativeGradient) >= 0 ? 1 : -1;
        await Assert.That(sign * value).IsEqualTo(expected[3]).Within(4e-10);
        await Assert.That(magnitude).IsEqualTo(expected[4]).Within(4e-10);
        await Assert.That(gradient.Scale(sign).Subtract(nativeGradient).Length).IsLessThanOrEqualTo(4e-10);
        await Assert.That(form.TryProjectPoint(Probe, out var projection)).IsTrue();
        await Assert.That(projection.OffsetFrom(new(expected[8], expected[9], expected[10])).Length)
            .IsLessThanOrEqualTo(4e-10);
        var (projectedValue, _, projectedMagnitude) = form.Evaluate(projection);
        await Assert.That(Math.Abs(projectedValue)).IsLessThanOrEqualTo(2e-14 * projectedMagnitude);

        for (var i = 0; i < patch.Pieces.Length; i++)
        {
            var piece = patch.Pieces.Span[i];
            await Assert.That(form.TryCompose(piece, out var field)).IsTrue();
            await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.OnSurface);
            await Assert.That(field.Domain).IsEqualTo(piece.Surface.ActiveSurfaceBounds);
            var polynomial = field.Polynomial;
            var at = 11 + 3 * i;
            await Assert.That(polynomial.DegreeU).IsEqualTo((int)expected[at]);
            await Assert.That(polynomial.DegreeV).IsEqualTo((int)expected[at + 1]);
            await Assert.That(polynomial.MaximumAbsoluteCoefficient).IsEqualTo(expected[at + 2]).Within(1e-11);
        }
        if (degree > 1)
            await Assert.That(patch.TryFitAlgebraicSupport(out _, degree - 1)).IsFalse();
    }

    [Test]
    public async Task Should_preserve_the_form_under_common_weight_rescaling_and_identify_a_separated_cell()
    {
        var reference = CreateInput("algebraic-cylinder");
        const double scale = 1e170;
        var rescaled = new BSplineSurface(reference.DegreeU, reference.DegreeV, reference.ControlPoints,
            reference.KnotsU, reference.KnotsV, reference.Weights.ToArray().Select(weight => weight * scale).ToArray());
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(rescaled);
        await Assert.That(patch.TryFitAlgebraicSupport(out var form, 2)).IsTrue();
        var projection = new Point3d(1, 0, .4);
        await Assert.That(form!.TryProjectPoint(new(1.2, 0, .4), out var result)).IsTrue();
        await Assert.That(result.OffsetFrom(projection).Length).IsLessThanOrEqualTo(2e-12);

        var otherPatch = SurfaceIntersections.PrepareSplineIntersectionPatch(
            CreateSurface(1, 1, 2, static (u, v) => new(2, u, v)));
        await Assert.That(form.TryCompose(otherPatch.Pieces.Span[0], out var field)).IsTrue();
        await Assert.That(field!.Relation).IsEqualTo(SplineImplicitFieldRelation.Separated);
    }

    [Test]
    public async Task Should_observe_cancellation_and_validate_the_requested_degree()
    {
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(CreateInput("algebraic-plane"));
        await Assert.That(() => patch.TryFitAlgebraicSupport(out _, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => patch.TryFitAlgebraicSupport(out _, 11)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => patch.TryFitAlgebraicSupport(out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface CreateInput(string name) => name switch
    {
        "algebraic-plane" => CreateSurface(1, 1, 2, static (u, v) => new(u, v, .2 + .3 * u - .1 * v), [1, .75, 1.4, 2]),
        "algebraic-cylinder" => CreateCylinder(),
        "algebraic-sphere" => CreateRevolution(0, 1),
        "algebraic-torus" => CreateRevolution(2, .5),
        "algebraic-paraboloid" => CreateGraph(2),
        "algebraic-cubic" => CreateGraph(3),
        "algebraic-crease" => CreateSurface(2, 1, 5, static (u, v) => new(u / 4d, v, Math.Abs(u / 4d - .5))),
        "algebraic-constant" => CreateSurface(1, 1, 2, static (_, _) => new(4, -3, 2)),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static BSplineSurface CreateGraph(int degree) => CreateSurface(degree, 2, degree + 1,
        (u, v) => new((double)u / degree, v / 2d, (u == degree ? 1 : 0) + (v == 2 ? 1 : 0)));

    private static BSplineSurface CreateCylinder()
    {
        (double X, double Y)[] ring = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0)];
        var middle = Math.Sqrt(.5);
        return CreateSurface(2, 1, 5, (u, v) => new(ring[u].X, ring[u].Y, v),
            [1, 1, middle, middle, 1, 1, middle, middle, 1, 1]);
    }

    private static BSplineSurface CreateRevolution(double major, double minor)
    {
        (double X, double Y)[] ring = [(1, 0), (1, 1), (0, 1)];
        var middle = Math.Sqrt(.5);
        return CreateSurface(2, 2, 3, (u, v) =>
        {
            var radius = major + minor * ring[v].X;
            return new(radius * ring[u].X, radius * ring[u].Y, minor * ring[v].Y);
        }, [1, middle, 1, middle, middle * middle, middle, 1, middle, 1]);
    }

    private static BSplineSurface CreateSurface(int degreeU, int degreeV, int countU, Func<int, int, Point3d> at,
        double[]? weights = null)
    {
        var points = new Point3d[countU * (degreeV + 1)];
        for (var u = 0; u < countU; u++)
        for (var v = 0; v <= degreeV; v++)
            points[u * (degreeV + 1) + v] = at(u, v);
        var knotsU = Knots(degreeU, countU);
        var knotsV = Knots(degreeV, degreeV + 1);
        return new(degreeU, degreeV, points, knotsU, knotsV, weights);

        static double[] Knots(int degree, int count)
        {
            var knots = new double[count + degree + 1];
            knots.AsSpan(degree + 1, count - degree - 1).Fill(.5);
            knots.AsSpan(count).Fill(1);
            return knots;
        }
    }
}
