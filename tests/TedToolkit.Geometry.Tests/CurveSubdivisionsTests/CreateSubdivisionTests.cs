namespace TedToolkit.Geometry.Tests.CurveSubdivisionsTests;

internal sealed class CreateSubdivisionTests
{
    private static readonly CurveSubdivisionOptions Options = new(.01, Math.PI / 18);

    /// <summary>Matches the native span metrics, tree bounds, and active traversal in each supported tree mode.</summary>
    [Test]
    [Arguments("cubic-spans")]
    [Arguments("cubic-full")]
    [Arguments("cubic-compressed")]
    [Arguments("line-compressed")]
    [Arguments("rational-window")]
    [Arguments("hermite")]
    public async Task Should_match_the_native_leaves_and_parent_statistics(string name)
    {
        var native = (await ReadReference())[name];
        ICurve3d source = name switch
        {
            "line-compressed" => new BSplineCurve(1, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)],
                [0, 0, .25, .75, 1, 1]),
            "rational-window" => new BSplineCurve(2, [default, new(1, 2, 0), new(3, 4, 0), new(5, 0, 1)],
                [0, 0, 0, .4, 1, 1, 1], [1, .5, 2, .75]),
            "hermite" => new HermiteCurve3d(default, new(3, 3, 0), new(4, 0, 0), new(3, -3, 0)),
            _ => Cubic(),
        };
        var window = name == "rational-window" ? new ParameterInterval(.1, .8) : (ParameterInterval?)null;
        var subdivision = source.CreateSubdivision(Options with
        {
            KeepFullTree = name == "cubic-full",
            ComputeParentData = name != "cubic-spans",
        }, window);

        await Assert.That(ReferenceEquals(source, subdivision.Tree.Owner)).IsTrue();
        var root = subdivision.Tree.Root!;
        var offset = 0;
        await Assert.That(subdivision.Spans.Count).IsEqualTo((int)native[offset++]);
        foreach (var leaf in subdivision.Spans)
        {
            await Match(leaf);
            var span = leaf.Bezier!;
            for (var i = 0; i <= 8; i++)
            {
                var sample = leaf.Interval.Evaluate(i / 8d);
                var position = source.Evaluate(sample);
                await Assert.That(span.Evaluate(sample).OffsetFrom(position).Length).IsLessThan(1e-10);
                await Assert.That(root.Bounds.Contains(position, 1e-12)).IsTrue();
            }
        }

        await MatchPoint(root.Bounds.Min);
        await MatchPoint(root.Bounds.Max);
        var active = subdivision.Tree.EnumerateLeaves().ToArray();
        await Assert.That(active.Length).IsEqualTo((int)native[offset++]);
        foreach (var node in active)
            await Match(node.Data!);
        if (native[offset++] == 1)
            await Match(root.Data!);
        else
            await Assert.That(root.Data).IsNull();
        await Assert.That(offset).IsEqualTo(native.Length);

        if (name == "line-compressed")
        {
            await Assert.That(root.IsLeaf).IsTrue();
            await Assert.That(root.Data!.Bezier).IsNull();
            await Assert.That(subdivision.Spans.Count).IsEqualTo(3);
        }
        if (name == "cubic-full")
        {
            var join = subdivision.Spans.Single(span => span.Interval.Max == .5);
            await Assert.That(join.EndContinuity.Parametric).IsEqualTo(CurveContinuityOrder.Second);
            await Assert.That(subdivision.Spans[0].StartContinuity.Parametric).IsEqualTo(CurveContinuityOrder.Discontinuous);
        }

        async Task Match(CurveSubdivisionData data)
        {
            await Assert.That(data.FirstSpanIndex).IsEqualTo((int)native[offset++]);
            await Assert.That(data.LastSpanIndex).IsEqualTo((int)native[offset++]);
            await Assert.That(data.Interval.Min).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(data.Interval.Max).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(data.ChordLength).IsEqualTo(native[offset++]).Within(1e-10);
            await Assert.That(data.ChordHeight).IsEqualTo(native[offset++]).Within(1e-10);
            await Assert.That(data.TurningAngle).IsEqualTo(native[offset++]).Within(2e-7);
            await MatchPoint(data.Start);
            await MatchPoint(data.End);
        }

        async Task MatchPoint(Point3d point)
        {
            var expected = new Point3d(native[offset++], native[offset++], native[offset++]);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-10);
        }
    }

    /// <summary>Matches native rejection of missing tolerances and a request that exceeds the split budget.</summary>
    [Test]
    public async Task Should_refuse_missing_tolerances_and_excessive_refinement()
    {
        var native = await ReadReference();
        await Assert.That(native["missing-tolerance"][0]).IsEqualTo(1);
        await Assert.That(native["split-limit"][0]).IsEqualTo(1);
        var curve = Cubic();
        await Assert.That(() => curve.CreateSubdivision(new())).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => curve.CreateSubdivision(Options with { MaximumChordLength = 1e-9, MinimumParameterRatio = 0 }))
            .Throws<ArithmeticException>();
        await Assert.That(() => curve.CreateSubdivision(Options, cancellationToken: new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Checks the approximation on a nonpolynomial curve even when the geometric tolerances are loose.</summary>
    [Test]
    public async Task Should_refit_an_ellipse_until_the_same_parameter_error_is_small()
    {
        ICurve3d ellipse = new Ellipse3d(Frame3d.Identity, 4, 2);
        const double tolerance = 1e-5;
        var result = ellipse.CreateSubdivision(new(10, 0, ApproximationTolerance: tolerance), new(.2, 1.1));

        await Assert.That(result.Spans.Count).IsGreaterThan(1);
        foreach (var leaf in result.Spans)
        for (var i = 0; i <= 40; i++)
        {
            var t = leaf.Interval.Evaluate(i / 40d);
            await Assert.That(leaf.Bezier!.Evaluate(t).OffsetFrom(ellipse.Evaluate(t)).Length).IsLessThan(tolerance);
        }
    }

    /// <summary>Keeps position jumps visible in the tree when a distant sibling is joined later.</summary>
    [Test]
    public async Task Should_keep_disconnected_spans_separate_when_combining_nodes()
    {
        var source = BSplineCurve.FromControlNet(1, [default, new(1, 0, 0), new(5, 0, 0), new(7, 0, 0), new(9, 0, 0)],
            [0, 0, .25, .25, .75, 1, 1]);
        var subdivision = source.CreateSubdivision(Options with { ComputeParentData = true });

        await Assert.That(subdivision.Tree.EnumerateLeaves().Count()).IsEqualTo(3);
        await Assert.That(subdivision.Spans[0].End.X).IsEqualTo(1);
        await Assert.That(subdivision.Spans[1].Start.X).IsEqualTo(5);
    }

    private static BSplineCurve Cubic() => new(3, [default, new(1, 2, 0), new(3, -1, 1), new(4, 1, 0), new(6, 0, 2)],
        [0, 0, 0, 0, .5, 1, 1, 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("curve_subdivision", "TEDTOOLKIT_CURVE_SUBDIVISION_REFERENCE");
}
