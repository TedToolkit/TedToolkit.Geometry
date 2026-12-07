using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class CertifiedProjectedMaximumTests
{
    private static readonly PlaneProjection3d Xy = PlaneProjection3d.Parallel(new(4, -3, 7), new(0, 0, 1));
    private static readonly ParameterInterval PointParameter = new(.25);

    [Test]
    [Arguments("affine", 1)]
    [Arguments("affine-slack", 1)]
    [Arguments("affine-excluded", 0)]
    [Arguments("affine-accepted", 1)]
    [Arguments("affine-cutoff", -1)]
    [Arguments("disjoint-domain", 0)]
    [Arguments("collapsed", 1)]
    [Arguments("interior", 1)]
    [Arguments("two-interiors", 1)]
    [Arguments("non-dyadic", 1)]
    [Arguments("knot", 1)]
    [Arguments("rational-interior", 1)]
    [Arguments("hermite", -1)]
    [Arguments("hermite-boundary", 1)]
    [Arguments("ellipse", 1)]
    [Arguments("unclamped", -1)]
    public async Task Should_match_pinned_single_maximum_witnesses_and_refusals(string name, int status)
    {
        var rows = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var expected = rows[$"certified-projected-single-{name}"];
        var query = Create(name);
        await Assert.That(expected[0]).IsEqualTo(status);
        if (status < 0)
        {
            await Assert.That(() => Query(query)).Throws<NotSupportedException>();
            return;
        }
        var result = Query(query);
        if (status == 0)
        {
            await Assert.That(result).IsNull();
            return;
        }
        var hit = result ?? throw new InvalidOperationException("The projected maximum is missing.");
        var witness = hit.Start;
        await Assert.That(hit.IsRange).IsFalse();
        await Assert.That(hit.Distance).IsEqualTo(expected[3]).Within(3e-12);
        await Assert.That(double.Hypot(witness.FirstPoint.X - witness.SecondPoint.X, witness.FirstPoint.Y - witness.SecondPoint.Y))
            .IsEqualTo(hit.Distance).Within(1e-13);
        if (name == "collapsed")
        {
            await Assert.That(witness.FirstParameter is >= 0 and <= 1 && witness.SecondParameter is >= 0 and <= 1).IsTrue();
            await Assert.That(witness.FirstPoint).IsEqualTo(query.First.Evaluate(witness.FirstParameter, witness.FirstSide));
            await Assert.That(witness.SecondPoint).IsEqualTo(query.Second.Evaluate(witness.SecondParameter, witness.SecondSide));
            return;
        }
        // The native rational ellipse ends at 1. The managed analytic quarter ellipse ends at pi/2.
        if (name == "ellipse")
            await Assert.That(expected[1]).IsEqualTo(1);
        var firstParameter = name == "ellipse" ? Math.PI / 2 : expected[1];
        await Assert.That(witness.FirstParameter).IsEqualTo(firstParameter).Within(6e-7);
        await Assert.That(witness.SecondParameter).IsEqualTo(expected[2]).Within(6e-7);
        var actual = new[] { witness.FirstPoint.X, witness.FirstPoint.Y, witness.FirstPoint.Z,
            witness.SecondPoint.X, witness.SecondPoint.Y, witness.SecondPoint.Z };
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i + 4]).Within(2e-7);
        if (name is "interior" or "two-interiors" or "non-dyadic" or "rational-interior")
        {
            double parameter = name == "non-dyadic" ? .37 : .5;
            var exactMaximum = name switch
            {
                "two-interiors" or "non-dyadic" => 3,
                "rational-interior" => Math.Sqrt(3 + 2 * Math.Sqrt(2)),
                _ => 2,
            };
            await Assert.That(witness.FirstParameter).IsEqualTo(parameter).Within(6e-7);
            await Assert.That(hit.Distance).IsEqualTo(exactMaximum).Within(3e-12);
        }
        if (name == "knot")
            await Assert.That(witness.FirstSide).IsEqualTo(SplineKnotSide.Right);
    }

    [Test]
    public async Task Should_use_tolerance_only_for_cutoff_and_keep_the_same_certified_search_result()
    {
        var a = new SegmentRecord(new(-1, 0, -2), new(1, 0, 2));
        var b = new SegmentRecord(new(-.4, .5, 1), new(.6, .5, 3));
        var exact = ProjectedCurveMaximumOperations.FindMaximum(a, b, Xy);
        var relaxed = ProjectedCurveMaximumOperations.FindMaximum(a, b, Xy, distanceTolerance: 3);
        var withCutoff = ProjectedCurveMaximumOperations.FindMaximum(a, b, Xy, distanceTolerance: .1, minimumDistance: 1.7);
        await Assert.That(exact).IsEqualTo(relaxed);
        await Assert.That(exact).IsEqualTo(withCutoff);
        await Assert.That(() => ProjectedCurveMaximumOperations.FindMaximum(a, b, Xy, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static CurvePairMaximum? Query(MaximumCase query) =>
        CertifiedProjectedCurveMaxima.FindMaximum(query.First, query.Second, Xy, query.Tolerance, query.Target, query.FirstRange, query.SecondRange);

    private static MaximumCase Create(string name)
    {
        var a = new LineSegment3d(new(-1, 0, -2), new(1, 0, 2));
        var b = new LineSegment3d(new(-.4, .5, 1), new(.6, .5, 3));
        var query = new MaximumCase(a, b);
        var axis = new LineSegment3d(new(0, 0, -1), new(0, 0, 1));
        var inside = Quadratic(.5, 3.5, .5);
        return name switch
        {
            "affine" => query,
            "affine-slack" => query with { Tolerance = .25 },
            "affine-excluded" => query with { Tolerance = .1, Target = 2 },
            "affine-accepted" => query with { Tolerance = .1, Target = 1.7 },
            "affine-cutoff" => query with { Target = Math.Sqrt(2.81) },
            "disjoint-domain" => query with { FirstRange = new(2, 3) },
            "collapsed" => new(axis, new LineSegment3d(new(1, 0, -1), new(1, 0, 1))),
            "interior" => new(inside, axis, SecondRange: PointParameter),
            "two-interiors" => new(inside, Quadratic(-.5, -1.5, -.5)),
            "non-dyadic" => new(Quadratic(2.8631, 3.2331, 2.6031), axis, FirstRange: new(.1, .8), SecondRange: PointParameter, Tolerance: .001),
            "knot" => new(new BSplineCurve(1, [new(-.1, .5, 1), new(0, 3, 2), new(.2, .75, 3)], [0, 0, .5, 1, 1]),
                axis, FirstRange: new(.1, .95), SecondRange: PointParameter),
            "rational-interior" => new(Quarter(), new LineSegment3d(new(-1, -1, -2), new(-1, -1, 2)), SecondRange: PointParameter),
            "hermite" => new(new HermiteCurve3d(new(0, .5, 0), new(0, 6, 0), new(0, .5, 0), new(0, -6, 0)),
                axis, SecondRange: PointParameter),
            "hermite-boundary" => new(new HermiteCurve3d(new(0, 1, 0), new(0, 1, 0), new(0, 3, 0), new(0, 3, 0)),
                axis, SecondRange: PointParameter),
            "ellipse" => new(new Ellipse3d(Frame3d.Identity, 3, 2), new LineSegment3d(new(4, -1, 0), new(4, -1, 2)),
                FirstRange: new(0, Math.PI / 2), SecondRange: PointParameter),
            "unclamped" => new(BSplineCurve.FromControlNet(2, [default, new(1, 1, 0), new(2, 2, 0), new(3, 2, 0)],
                [0, 1, 2, 3, 4, 5, 6]), axis, FirstRange: new(2.2, 3.8), SecondRange: PointParameter),
            _ => throw new ArgumentException("Unknown projected maximum test case.", nameof(name)),
        };
    }

    private static BSplineCurve Quadratic(double y0, double y1, double y2) =>
        new(2, [new(0, y0, 0), new(0, y1, 0), new(0, y2, 0)], [0, 0, 0, 1, 1, 1]);

    private static HomogeneousBSplineCurve Quarter()
    {
        const double w = .7071067811865475244;
        return new(2, [new(new(1, 0, 0), 1), new(new(w, w, 0), w), new(new(0, 1, 0), 1)], [0, 0, 0, 1, 1, 1]);
    }

    private readonly record struct MaximumCase(ICurve3d First, ICurve3d Second,
        ParameterInterval? FirstRange = null, ParameterInterval? SecondRange = null, double Tolerance = 0, double? Target = null);
}
