namespace TedToolkit.Geometry.Tests;

internal sealed class CoincidentSplineTracesTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Square = new(0, 0, 2, 2);
    private static readonly PlanarSurface3d XY = new(default, new(1, 0, 0), new(0, 1, 0));

    [Test]
    [Arguments("coincident-rectangles")]
    [Arguments("coincident-identical")]
    [Arguments("coincident-reversed")]
    [Arguments("coincident-skew")]
    [Arguments("coincident-touch-edge")]
    [Arguments("coincident-separated")]
    [Arguments("coincident-rational-plane")]
    [Arguments("coincident-cylinder")]
    [Arguments("coincident-cylinder-periodic")]
    public async Task Should_bound_the_shared_region_and_match_the_pinned_witnesses(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var (first, second) = Input(name);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, Tolerance, out var result)).IsTrue();
        var pieces = result!.Curves.ToArray();
        // The analytic line clip also keeps the short left edge between the two native open ends.
        await Assert.That(pieces.Length).IsEqualTo((int)expected[0] + (name == "coincident-skew" ? 1 : 0));
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.Junctions.Length).IsEqualTo(0);
        foreach (var piece in pieces)
        {
            await Assert.That(piece.IsCoincidentBoundary).IsTrue();
            await Assert.That(piece.IsTangent).IsTrue();
            await Assert.That(piece.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.FirstParameters.Knots)).IsTrue();
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.SecondParameters.Knots)).IsTrue();
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            for (var i = 0; i <= 20; i++)
            {
                var t = range.Evaluate(i / 20d);
                await CheckLifts(first, second, piece, t, piece.Curve.Evaluate(t));
            }
        }

        var radial = name.StartsWith("coincident-cylinder", StringComparison.Ordinal);
        for (var index = 1; index < expected.Length;)
        {
            await Assert.That(expected[index++]).IsEqualTo(3);
            for (var station = 0; station < 5; station++, index += 7)
            {
                var point = new Point3d(expected[index], expected[index + 1], expected[index + 2]);
                var (piece, t, distance) = Closest(pieces, point);
                await Assert.That(distance).IsLessThanOrEqualTo(4 * Tolerance);
                var (a, b) = await CheckLifts(first, second, piece, t, point);
                if (!radial)
                {
                    await Assert.That(a.OffsetFrom(new(expected[index + 3], expected[index + 4])).Length)
                        .IsLessThanOrEqualTo(5 * Tolerance);
                    await Assert.That(b.OffsetFrom(new(expected[index + 5], expected[index + 6])).Length)
                        .IsLessThanOrEqualTo(5 * Tolerance);
                }
            }
        }

        if (name == "coincident-skew")
        {
            var point = new Point3d(0, .094, 0);
            var (piece, t, distance) = Closest(pieces, point);
            await Assert.That(distance).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(piece.Curve.EvaluateWithDerivative(t).Derivative.Y).IsLessThan(0);
        }
        if (name == "coincident-reversed")
        {
            var (piece, t, _) = Closest(pieces, new(1.5, .5, 0));
            var x = piece.Curve.EvaluateWithDerivative(t).Derivative.X;
            await Assert.That(x).IsGreaterThan(0);
        }
        if (name == "coincident-cylinder-periodic")
        {
            var bounds = first.Surface.ActiveSurfaceBounds;
            foreach (var u in new[] { bounds.Min.X, bounds.Max.X })
                await Assert.That(pieces.Any(piece =>
                {
                    var t = double.Lerp(piece.Curve.DomainStart, piece.Curve.DomainEnd, .5);
                    return Math.Abs(piece.FirstParameters.Evaluate(t).X - u) <= 1e-8;
                })).IsTrue();
        }
    }

    [Test]
    public async Task Should_keep_all_four_sides_of_an_overlap_narrower_than_the_sampling_step()
    {
        var a = Plane(XY, Square);
        var b = Plane(XY, new(1.9996, .4, 3, 1.4));
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Curves.Length).IsEqualTo(4);
        var perimeter = result.Curves.ToArray().Sum(piece =>
            piece.Curve.Evaluate(piece.Curve.DomainEnd).OffsetFrom(piece.Curve.Evaluate(piece.Curve.DomainStart)).Length);
        await Assert.That(perimeter).IsEqualTo(2.0008).Within(1e-10);
    }

    private static (FittedSplineIntersectionTrace Piece, double T, double Distance) Closest(
        FittedSplineIntersectionTrace[] pieces, Point3d point)
    {
        FittedSplineIntersectionTrace? closest = null;
        var t = 0d;
        var distance = double.PositiveInfinity;
        foreach (var piece in pieces)
        {
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            var hit = piece.Curve.DropPoint(point, new(), range).Solution;
            if (hit is not { } answer || answer.Distance >= distance)
                continue;
            (closest, t, distance) = (piece, answer.Parameters.Min, answer.Distance);
        }
        return (closest ?? throw new InvalidOperationException("There is no fitted boundary."), t, distance);
    }

    private static async Task<(Point2d First, Point2d Second)> CheckLifts(PreparedSplineIntersectionPatch first,
        PreparedSplineIntersectionPatch second, FittedSplineIntersectionTrace piece, double t, Point3d point)
    {
        var u = piece.FirstParameters.Evaluate(t);
        var v = piece.SecondParameters.Evaluate(t);
        var a = new Point2d(u.X, u.Y);
        var b = new Point2d(v.X, v.Y);
        await Check(first, a);
        await Check(second, b);
        return (a, b);

        async Task Check(PreparedSplineIntersectionPatch patch, Point2d uv)
        {
            var box = patch.Surface.ActiveSurfaceBounds;
            await Assert.That(box.Contains(uv, 1e-12)).IsTrue();
            var p = box.Clamp(uv);
            await Assert.That(patch.Surface.Evaluate(p.X, p.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(5 * Tolerance);
        }
    }

    private static (PreparedSplineIntersectionPatch First, PreparedSplineIntersectionPatch Second) Input(string name)
    {
        var a = Plane(XY, Square);
        var w = Math.Sqrt(.5);
        return name switch
        {
            "coincident-identical" => (a, a),
            "coincident-rectangles" => (a, Plane(XY, new(1, .5, 3, 1.5))),
            "coincident-reversed" => (a, Plane(new(default, new(0, 1, 0), new(1, 0, 0)), new(.5, 1, 1.5, 3))),
            "coincident-skew" => (a, Plane(new(new(1, .2, 0), new(w, w, 0), new(-w, w, 0)), new(-.8, -.65, .8, .65))),
            "coincident-touch-edge" => (a, Plane(XY, new(2, .2, 3, 1.8))),
            "coincident-separated" => (a, Plane(XY, new(2.5, .25, 3, 1.8))),
            "coincident-rational-plane" => (SurfaceIntersections.PrepareSplineIntersectionPatch(
                new(1, 1, [new(.5, .5, 0), new(.5, 1.5, 0), new(2.5, .5, 0), new(2.5, 1.5, 0)],
                    [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 2, 2])), a),
            "coincident-cylinder" => (Cylinder(0, 0, 105), Cylinder(.25, 30, 125)),
            "coincident-cylinder-periodic" => (Cylinder(0, 0, 360), Cylinder(.25, 0, 360)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static PreparedSplineIntersectionPatch Plane(PlanarSurface3d plane, Bounds2d domain) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(plane, domain);

    private static PreparedSplineIntersectionPatch Cylinder(double z, double fromDegrees, double toDegrees)
    {
        if (!Frame3d.TryCreate(new(0, 0, z), new(1, 0, 0), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The test cylinder frame could not be created.");
        var form = SurfaceSplineForm.CreateOnOwnArcs(new CylinderFaceLabel(frame, 1),
            new(fromDegrees * Math.PI / 180, 0, toDegrees * Math.PI / 180, 1));
        return SurfaceIntersections.PrepareAnalyticIntersectionPatch(form);
    }
}
