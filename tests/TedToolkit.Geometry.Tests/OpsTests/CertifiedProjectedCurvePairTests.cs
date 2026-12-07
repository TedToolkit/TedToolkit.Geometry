using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class CertifiedProjectedCurvePairTests
{
    private static readonly PlaneProjection3d Xy = PlaneProjection3d.Parallel(new(4, -3, 7), new(0, 0, 1));

    [Test]
    [Arguments("equal", 2)]
    [Arguments("equal-zero", 2)]
    [Arguments("narrow", 1)]
    [Arguments("wide", 2)]
    [Arguments("cutoff-one", 1)]
    [Arguments("cutoff-empty", 0)]
    [Arguments("cutoff-two", 2)]
    [Arguments("rounded-band", 2)]
    [Arguments("deduplicate", 1)]
    [Arguments("clipped", 1)]
    [Arguments("rational", 1)]
    [Arguments("oblique", 2)]
    public async Task Should_match_pinned_isolated_maximum_sets_and_spatial_witnesses(string name, int count)
    {
        var expected = (await Native())[$"certified-projected-pair-{name}"];
        var query = MakeCase(name);
        var actual = Query(query);
        await Assert.That(actual.Length).IsEqualTo(count);
        await Assert.That(actual.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < actual.Length; i++)
        {
            var hit = actual[i];
            await Assert.That(hit.IsRange).IsFalse();
            var w = hit.Start;
            var row = new[] { w.FirstParameter, w.SecondParameter, hit.Distance,
                w.FirstPoint.X, w.FirstPoint.Y, w.FirstPoint.Z, w.SecondPoint.X, w.SecondPoint.Y, w.SecondPoint.Z };
            for (var j = 0; j < row.Length; j++)
                await Assert.That(row[j]).IsEqualTo(expected[1 + i * row.Length + j]).Within(2e-11).Because($"{name} value {i}:{j}");
            var n = query.Normal;
            var delta = w.FirstPoint.OffsetFrom(w.SecondPoint);
            await Assert.That(n.Cross(delta).Cross(n).Length).IsEqualTo(hit.Distance).Within(2e-13);
        }
        if (name is "equal" or "equal-zero")
            foreach (var hit in actual)
                await Assert.That(hit.Distance).IsEqualTo(Math.Sqrt(2.5)).Within(1e-13);
        if (name == "rational")
            await Assert.That(actual.Single().Distance).IsEqualTo(4.408015599603469).Within(1e-12);
    }

    [Test]
    [Arguments("rounded-refusal")]
    [Arguments("continuous")]
    [Arguments("turning")]
    public async Task Should_match_pinned_refusal_when_a_complete_isolated_set_cannot_be_proved(string name)
    {
        var expected = (await Native())[$"certified-projected-pair-{name}"];
        await Assert.That(expected.Single()).IsEqualTo(-1);
        await Assert.That(() => Query(MakeCase(name))).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_use_finite_line_intervals_and_preserve_their_native_parameters()
    {
        var a = new Line3d(new(0, 0, 5), new(3, 0, 0));
        var b = new Line3d(new(0, 1, -3), new(1, 0, 0));
        var result = CertifiedProjectedCurveMaxima.FindAll(a, b, Xy, firstInterval: new(-1, 1), secondInterval: new(0, 1));
        var hit = result.Single();
        await Assert.That(hit.Start.FirstParameter).IsEqualTo(-1);
        await Assert.That(hit.Start.SecondParameter).IsEqualTo(1);
        await Assert.That(hit.Start.FirstPoint).IsEqualTo(new Point3d(-3, 0, 5));
        await Assert.That(hit.Start.SecondPoint).IsEqualTo(new Point3d(1, 1, -3));
        await Assert.That(hit.Distance).IsEqualTo(Math.Sqrt(17)).Within(1e-13);
        await Assert.That(() => CertifiedProjectedCurveMaxima.FindAll(a, b, Xy))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => CertifiedProjectedCurveMaxima.FindAll(a, b, Xy, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_leave_continuous_results_available_through_the_general_projected_query()
    {
        var query = MakeCase("continuous");
        var first = (LineSegment3d)CurveConverter.ToKernel(query.First);
        var second = (LineSegment3d)CurveConverter.ToKernel(query.Second);
        var result = first.ToBSplineCurve().FindProjectedMaxima(second.ToBSplineCurve(), Xy);
        await Assert.That(result.Any(hit => hit.IsRange && Math.Abs(hit.Distance - 1) <= 1e-12)).IsTrue();
    }

    private static CurvePairMaximum[] Query(QueryCase query) =>
        ProjectedCurveMaximumOperations.FindAll(query.First, query.Second, PlaneProjection3d.Parallel(new(4, -3, 7), query.Normal),
            query.Tolerance, query.Target, query.FirstRange, query.SecondRange);

    private static QueryCase MakeCase(string name)
    {
        var a = new SegmentRecord(new(-1, 0, -2), new(1, 0, 2));
        var b = new SegmentRecord(new(-.5, .5, 1), new(.5, .5, 3));
        var asym = new SegmentRecord(new(-.4, .5, 1), new(.6, .5, 3));
        var near = b with { End = new(.5 + 4 * 2.220446049250313e-16, .5, 3) };
        var query = new QueryCase(a, b, new(0, 0, 1), 0, null, null, null);
        if (name == "deduplicate")
        {
            var x = new SegmentRecord(default, new(1, 0, 0));
            return query with { First = x, Second = x, FirstRange = new(.3, .30001), SecondRange = new(.3, .30001), Tolerance = 1e-8 };
        }
        if (name == "clipped")
        {
            var path = new SplineCurveRecord(1, [default, new(1, 1, 0), new(2, 0, 1)], [0, 0, .5, 1, 1], []);
            return query with { First = path, Second = a, FirstRange = new(.1, .4), SecondRange = new(.2, .8), Tolerance = .3 };
        }
        if (name == "rational")
        {
            var spline = new HomogeneousSplineCurveRecord(2,
                [new(new(11.842545634155265, 7.344713691606567, 5.46251826429733), 1),
                 new(new(6.776096256477461, 10.257732173030126, 5.881478943491939), .829018189211171),
                 new(new(1.8974778199934033, 11.021078891759203, 6.655645433105123), 1)], [0, 0, 0, 1, 1, 1]);
            return query with { First = spline, Second = spline, Tolerance = 1e-4,
                FirstRange = new(.11409671825899509, .43561427937496744), SecondRange = new(.03474215986040488, .4670833692125368) };
        }
        if (name is "oblique" or "turning")
        {
            var oblique = name == "oblique";
            var spline = new SplineCurveRecord(2,
                [default, new(.5, oblique ? 5 : 1, 0), new(1, oblique ? 12 : 0, 0)], [0, 0, 0, 1, 1, 1], []);
            return query with { First = spline, Second = spline, Normal = oblique ? new(.6, 0, .8) : query.Normal, Tolerance = oblique ? 0 : 1e-4 };
        }
        return name switch
        {
            "equal" => query with { Tolerance = 1e-8 },
            "equal-zero" => query,
            "narrow" => query with { Second = asym, Tolerance = .01 },
            "wide" => query with { Second = asym, Tolerance = .25 },
            "cutoff-one" => query with { Second = asym, Tolerance = .25, Target = 1.8 },
            "cutoff-empty" => query with { Second = asym, Tolerance = .25, Target = 2 },
            "cutoff-two" => query with { Second = asym, Tolerance = .25, Target = 1 },
            "rounded-refusal" => query with { Second = near },
            "rounded-band" => query with { Second = near, Tolerance = 1e-8 },
            "continuous" => query with { First = new SegmentRecord(new(0, 0, -1), new(0, 0, 1)),
                Second = new SegmentRecord(new(1, 0, -1), new(1, 0, 1)), Tolerance = 1e-8 },
            _ => throw new ArgumentException("Unknown projected curve pair case.", nameof(name)),
        };
    }

    private readonly record struct QueryCase(CurveRecord First, CurveRecord Second, Vector3d Normal, double Tolerance,
        double? Target, ParameterInterval? FirstRange, ParameterInterval? SecondRange);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
