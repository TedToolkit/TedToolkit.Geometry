using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineContinuationTests
{
    [Test]
    public async Task Should_continue_a_rational_patch_on_both_axes_without_moving_its_original_chart()
    {
        var s = Math.Sqrt(.5);
        var source = new BSplineSurface(2, 1,
            [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1),
                new(-1, 1, 0), new(-1, 1, 1), new(-1, 0, 0), new(-1, 0, 1)],
            [0, 0, 0, 1, 1, 2, 2, 2], [0, 0, 1, 1], [1, 1, s, s, 1, 1, s, s, 1, 1]);
        var extended = StepGeometryReader.ContinueStepSplineToTrimBounds(source, new(-.03, -.01, 2.04, 1.02), 1e-6);
        await Assert.That(extended).IsNotNull();
        for (var i = 0; i <= 20; i++)
            for (var j = 0; j <= 20; j++)
            {
                var u = i / 10d;
                var v = j / 20d;
                var before = source.Evaluate(u, v);
                var after = extended!.Evaluate(u, v);
                await Assert.That(after.OffsetFrom(before).Length).IsLessThan(1e-11);
            }

        foreach (var uv in new Point2d[] { new(-.03, .5), new(2.04, -.01), new(2.02, 1.02) })
        {
            var p = extended!.Evaluate(uv.X, uv.Y);
            await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(1).Within(1e-11);
        }

        await Assert.That(StepGeometryReader.ContinueStepSplineToTrimBounds(source, new(-.052, 0, 2.04, 1), 1e-6)).IsNotNull();
        await Assert.That(StepGeometryReader.ContinueStepSplineToTrimBounds(source, new(-.102, 0, 2.04, 1), 1e-6)).IsNull();
        await Assert.That(StepGeometryReader.ContinueStepSplineToTrimBounds(source, new(0, 0, 2, 1), 1e-6)).IsNull();
    }

    /// <summary>Continues a short STEP end span to the authored trim without snapping past it.</summary>
    [Test]
    public async Task Should_extend_only_to_the_authored_end_of_a_short_span()
    {
        const double trimEnd = 1.00000001;
        const double lastInterior = .9999996;
        const double uncertainty = 1e-9;
        var last = FormattableString.Invariant($"{lastInterior:R}");
        var target = FormattableString.Invariant($"{trimEnd:R}");
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp");
        var source = File.ReadAllText(path).Replace(
            "#20=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#4),(#2,#3)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);",
            $"""
            #901=CARTESIAN_POINT('',({last},0.,0.));
            #902=CARTESIAN_POINT('',({last},1.,0.));
            #903=CARTESIAN_POINT('',(1.,0.,0.));
            #904=CARTESIAN_POINT('',(1.,1.,0.));
            #20=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#4),(#901,#902),(#903,#904)),.UNSPECIFIED.,.F.,.F.,.F.,(2,1,2),(2,2),(0.,{last},1.),(0.,1.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);
        (int Id, string OtherCoordinates)[] rightSide = [(2, "0.,0."), (3, "1.,0."), (101, "0."), (128, "0."), (129, "1."), (141, "1.")];
        foreach (var (id, rest) in rightSide)
            source = source.Replace($"#{id}=CARTESIAN_POINT('',(1.,{rest}));",
                $"#{id}=CARTESIAN_POINT('',({target},{rest}));", StringComparison.Ordinal);

        // The native STEP rule permits 10% of the original last span. The shared geometry
        // default would mirror the adjacent knot to 1.0000004 and extend by the whole span.
        source = source.Replace("LENGTH_MEASURE(0.0001)", "LENGTH_MEASURE(0.000000001)", StringComparison.Ordinal);
        var reader = new StepGeometryReader(StepPart21.Parse(source), 27);
        await Assert.That(reader.Context.DistanceUncertaintyMillimeters).IsEqualTo(uncertainty);
        var record = reader.ReadSplineFace(85);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var spline = (BSplineSurface)SurfaceConverter.ToKernel(record.Faces.Single().Surface!);
        await Assert.That(spline.DomainU.End).IsEqualTo(trimEnd);
        await Assert.That(spline.KnotsU.SequenceEqual([0d, 0d, lastInterior, trimEnd, trimEnd])).IsTrue();
        await Assert.That(spline.KnotsV.SequenceEqual([0d, 0d, 1d, 1d])).IsTrue();
        foreach (var u in new[] { .5, lastInterior, 1d, trimEnd })
            await Assert.That(spline.Evaluate(u, .5).OffsetFrom(new(u, .5, 0)).Length).IsLessThan(uncertainty);
    }
    [Test]
    public async Task Should_bound_each_extension_by_the_original_end_span_even_when_both_ends_move()
    {
        var plane = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var both = Extend(-.099, 1.099);
        await Assert.That(both).IsNotNull();
        await Assert.That(both!.DomainU.Start).IsEqualTo(-.099);
        await Assert.That(both.DomainU.End).IsEqualTo(1.099);
        await Assert.That(Extend(-.1, 1)).IsNotNull();
        await Assert.That(Extend(double.BitDecrement(-.1), 1)).IsNull();
        await Assert.That(Extend(-.102, 1.099)).IsNull();
        await Assert.That(Extend(0, 1.102)).IsNull();

        BSplineSurface? Extend(double low, double high) =>
            StepGeometryReader.ContinueStepSplineToTrimBounds(plane, new(low, 0, high, 1), 1e-6);
    }

    [Test]
    public async Task Should_require_matching_boundary_weight_ratios_before_treating_a_patch_as_closed()
    {
        var open = Patch(9);
        var extended = StepGeometryReader.ContinueStepSplineToTrimBounds(open, new(0, 0, 1.02, 1), 1e-6);
        await Assert.That(extended).IsNotNull();
        await Assert.That(open.Evaluate(0, .5).Y).IsEqualTo(5d).Within(1e-11);
        await Assert.That(open.Evaluate(1, .5).Y).IsEqualTo(9d).Within(1e-11);
        for (var i = 0; i <= 20; i++)
        {
            var u = i / 20d;
            await Assert.That(extended!.Evaluate(u, .5).OffsetFrom(open.Evaluate(u, .5)).Length).IsLessThan(1e-11);
        }

        var closed = Patch(1);
        await Assert.That(StepGeometryReader.ContinueStepSplineToTrimBounds(closed, new(0, 0, 1.02, 1), 1e-6)).IsNull();
        await Assert.That(StepGeometryReader.ContinueStepSplineToTrimBounds(closed, new(0, 0, 1, 1.01), 1e-6)).IsNotNull();

        static BSplineSurface Patch(double endWeight) => new(2, 1,
            [new(0, 0, 0), new(0, 10, 0), new(5, 0, 5), new(5, 10, 5), new(0, 0, 0), new(0, 10, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, 1, 1, 1, endWeight]);
    }

    [Test]
    public async Task Should_allow_an_unclamped_opposite_end_and_reject_an_unclamped_extension_end()
    {
        var patch = BSplineSurface.CreateUnclamped(2, 1,
            [new(0, 0, 0), new(0, 0, 1), new(1, 1, 0), new(1, 1, 1), new(2, 0, 0), new(2, 0, 1)],
            [-2, -1, 0, 1, 1, 1], [0, 0, 1, 1]);
        var extended = StepGeometryReader.ContinueStepSplineToTrimBounds(patch, new(0, 0, 1.04, 1), 1e-6);
        await Assert.That(extended).IsNotNull();
        for (var i = 0; i <= 20; i++)
        {
            var u = i / 20d;
            await Assert.That(extended!.Evaluate(u, .5).OffsetFrom(patch.Evaluate(u, .5)).Length).IsLessThan(1e-11);
        }
        await Assert.That(StepGeometryReader.ContinueStepSplineToTrimBounds(patch, new(-.01, 0, 1, 1), 1e-6)).IsNull();

        var weighted = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], [.01, .01, 1, 1]);
        await Assert.That(StepGeometryReader.ContinueStepSplineToTrimBounds(weighted, new(-.05, 0, 1, 1), 1e-6)).IsNull();
    }

    [Test]
    [Arguments("0.02", true)]
    [Arguments("0.06", true)]
    [Arguments("0.09", true)]
    [Arguments("0.091", false)]
    public async Task Should_extend_a_shortened_support_only_when_its_authored_trims_are_close_to_its_domain(
        string authoredStart, bool accepted)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_shell.stp");
        var source = File.ReadAllText(path).Replace(
            "#20=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#1,#4),(#2,#3)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);",
            $"""
            #901=CARTESIAN_POINT('',({authoredStart},0.,0.));
            #902=CARTESIAN_POINT('',({authoredStart},1.,0.));
            #20=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#901,#902),(#2,#3)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),({authoredStart},1.),(0.,1.),.UNSPECIFIED.);
            """, StringComparison.Ordinal);
        var reader = new StepGeometryReader(StepPart21.Parse(source), 27);
        if (!accepted)
        {
            await Assert.That(() => reader.ReadSplineFace(85)).Throws<StepGeometryException>();
            return;
        }

        var record = reader.ReadSplineFace(85);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record);
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(1).Within(1e-8);
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(record.Faces.Single().Surface!);
        await Assert.That(spline.DomainU.Start).IsEqualTo(0).Within(1e-12);
        await Assert.That(spline.Evaluate(.5, .5).OffsetFrom(new(.5, .5, 0)).Length).IsLessThan(1e-10);
    }
}
