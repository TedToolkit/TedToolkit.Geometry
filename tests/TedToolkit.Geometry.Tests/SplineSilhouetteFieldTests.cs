namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSilhouetteFieldTests
{
    private static readonly PlaneProjection3d View = PlaneProjection3d.Parallel(default, new(0, 0, 1));
    private static readonly double[] QuadraticKnots = [0, 0, 0, 1, 1, 1];

    [Test]
    [Arguments("wall")]
    [Arguments("wall-eye")]
    [Arguments("bowl")]
    [Arguments("hidden-left")]
    [Arguments("hidden-right")]
    public async Task Should_match_native_regular_silhouette_tangents(string name)
    {
        var reference = await Native();
        var row = reference[name];
        var surface = name switch
        {
            "bowl" => Bowl(),
            "hidden-left" or "hidden-right" => HiddenWall(),
            _ => Wall([.16, -.24, .36]),
        };
        var projection = name switch
        {
            "wall-eye" => PlaneProjection3d.Perspective(default, default, new(-.5025, .2, 2)),
            "bowl" => PlaneProjection3d.Parallel(default, new(1, 2, 3)),
            _ => View,
        };
        await Assert.That(surface.TryEvaluateSilhouetteField(row[0], row[1], projection, out var field)).IsTrue();
        await Assert.That(Math.Abs(field.Value) < 1e-6).IsEqualTo(row[2] == 1d);
        await Assert.That(Math.Abs(field.Value)).IsLessThan(1e-13);
        await Assert.That(field.Point.OffsetFrom(new(row[3], row[4], row[5])).Length).IsLessThan(1e-13);
        await Assert.That(field.Normal.Subtract(new(row[6], row[7], row[8])).Length).IsLessThan(1e-12);
        await Assert.That(field.Tangent.Subtract(new(row[9], row[10], row[11])).Length).IsLessThan(1e-12);
        await Assert.That((field.ParameterTangent - new Vector2d(row[12], row[13])).Length).IsLessThan(1e-11);
        await Assert.That(Math.Abs(field.Gradient.Dot(field.ParameterTangent))).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_differentiate_the_perspective_equation_away_from_the_contour()
    {
        var surface = Bowl([1, 2, 1.5, 2, 1, .5, 3, 2, 1]);
        var eye = new Point3d(-2, 1.5, 4);
        var projection = PlaneProjection3d.Perspective(default, default, eye);
        const double u = .31;
        const double v = .47;
        const double h = 1e-5;
        await Assert.That(surface.TryEvaluateSilhouetteField(u, v, projection, out var field)).IsTrue();
        var nearbyU = (Measure(u + h, v) - Measure(u - h, v)) / (2 * h);
        var nearbyV = (Measure(u, v + h) - Measure(u, v - h)) / (2 * h);
        await Assert.That(field.Gradient.X).IsEqualTo(nearbyU).Within(1e-8);
        await Assert.That(field.Gradient.Y).IsEqualTo(nearbyV).Within(1e-8);
        var (_, du, dv) = surface.EvaluateWithDerivatives(u, v);
        await Assert.That(du.Scale(field.ParameterTangent.X).Add(dv.Scale(field.ParameterTangent.Y))
            .Subtract(field.Tangent).Length).IsLessThan(1e-12);

        double Measure(double x, double y)
        {
            var (point, a, b) = surface.EvaluateWithDerivatives(x, y);
            var normal = a.Cross(b);
            var view = point.OffsetFrom(eye);
            return normal.Dot(view) / (normal.Length * view.Length);
        }
    }

    [Test]
    public async Task Should_certify_a_peak_between_the_regular_projected_search_seeds()
    {
        var reference = await Native();
        var surface = HiddenWall();
        var body = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        var target = new Point3d(0, .1, 4);
        var left = reference["hidden-left"];
        var right = reference["hidden-right"];
        var expected = double.Hypot(left[3], left[4] - target.Y);
        await Assert.That(body.TryFindFarthestProjectedPointOnFace(new(0), target, View, 1e-7,
            out var witness, out var bounds)).IsTrue();
        var u = witness.SurfaceParameters.X;
        await Assert.That(Math.Min(Math.Abs(u - left[0]), Math.Abs(u - right[0]))).IsLessThan(1e-7);
        await Assert.That(witness.SurfaceParameters.Y).IsEqualTo(1d);
        await Assert.That(double.Hypot(witness.Point.X, witness.Point.Y - target.Y)).IsEqualTo(expected).Within(1e-7);
        await Assert.That(bounds.Length).IsLessThanOrEqualTo(1e-7);
        await Assert.That(bounds.Max).IsGreaterThanOrEqualTo(expected);
    }

    [Test]
    public async Task Should_handle_an_underflowing_cross_product_and_an_eye_at_the_sample()
    {
        const double scale = 1e-200;
        var surface = new BSplineSurface(1, 1, [default, new(0, scale, 0), new(scale, 0, 0), new(scale, scale, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(surface.TryEvaluateSilhouetteField(.3, .4, View, out var field)).IsTrue();
        await Assert.That(field.Normal).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(field.Value).IsEqualTo(1d);
        await Assert.That(field.Tangent).IsEqualTo(default(Vector3d));
        var projection = PlaneProjection3d.Perspective(default, default, field.Point);
        await Assert.That(surface.TryEvaluateSilhouetteField(.3, .4, projection, out _)).IsFalse();
    }

    private static BSplineSurface HiddenWall() => Wall([0, 0, 2, -3, 2, 0, 0]);

    private static BSplineSurface Wall(double[] x)
    {
        var degree = x.Length - 1;
        var rows = new Point3d[2 * x.Length];
        var knots = new double[2 * x.Length];
        for (var i = 0; i < x.Length; i++)
        {
            rows[2 * i] = new(x[i], 0, (double)i / degree);
            rows[2 * i + 1] = new(x[i], 1, (double)i / degree);
            knots[x.Length + i] = 1;
        }
        return new(degree, 1, rows, knots, [0, 0, 1, 1]);
    }

    private static BSplineSurface Bowl(ReadOnlySpan<double> weights = default) => new(2, 2,
        [new(0, 0, 0), new(0, .5, 0), new(0, 1, 1),
         new(.5, 0, 0), new(.5, .5, 0), new(.5, 1, 1),
         new(1, 0, 1), new(1, .5, 1), new(1, 1, 2)], QuadraticKnots, QuadraticKnots, weights);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("silhouette_field", "TEDTOOLKIT_SILHOUETTE_FIELD_REFERENCE");
}
