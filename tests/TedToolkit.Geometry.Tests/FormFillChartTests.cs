namespace TedToolkit.Geometry.Tests;

internal sealed class FormFillChartTests
{
    private static readonly Bounds2d CylinderDomain = new(2, -1, 6, 3);
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d Large = new(0, 0, 2, 2);

    [Test]
    public async Task Should_preserve_ordered_trim_and_knot_cell_geometry()
    {
        var native = await ReadNative();
        var rectangle = FormFillTrim.FromRectangle(CylinderDomain);
        var notch = NotchedTrim();
        await SplineSpaceTests.Match(rectangle.Points.ToArray().SelectMany(p => new[] { p.X, p.Y }).ToArray(), native["rectangle"], "rectangle corners");
        await SplineSpaceTests.Match([rectangle.IsRectangular ? 1 : 0, notch.IsRectangular ? 1 : 0], native["trim-classes"], "trim classification");
        await SplineSpaceTests.Match(FormFillChart.GetQuarters(CylinderDomain).SelectMany(Flatten).ToArray(), native["quarters"], "quarter order");
        var cells = FormFillChart.GetKnotCells([0, 0, .5, .5, 1, 1], [0, 0, .25, .75, 1, 1], new(.1, .15, .9, .8));
        await SplineSpaceTests.Match(cells.SelectMany(Flatten).ToArray(), native["cells"], "knot cells in source order");
        await Assert.That(notch.Contains(new(.5, 1.5))).IsTrue();
        await Assert.That(notch.Contains(new(1.5, 1.5))).IsFalse();
        await Assert.That(notch.Contains(new(1 + 1e-12, 1.5))).IsTrue();
        await Assert.That(notch.Contains(new(1 + 1e-6, 1.5))).IsFalse();
        await Assert.That(notch.Contains(new(double.NaN, 1))).IsFalse();
        var points = rectangle.Points.ToArray();
        Array.Reverse(points);
        var copied = new FormFillTrim(points);
        var captured = points[0];
        points[0] = default;
        await Assert.That(copied.IsRectangular && copied.Points[0] == captured).IsTrue();
    }

    [Test]
    public async Task Should_restrict_a_rational_chart_and_keep_its_parameters_and_partials()
    {
        var native = await ReadNative();
        var surface = Cylinder();
        var cut = FormFillChart.Restrict(surface, new(3, 0, 5, 2));
        await SplineSpaceTests.Match([.. cut.KnotsU, .. cut.KnotsV], native["restricted-knots"], "restricted original knots");
        var weights = new List<double>();
        for (var j = 0; j < 2; j++)
        for (var i = 0; i < 3; i++)
        {
            var q = cut.ControlPoints[2 * i + j];
            weights.AddRange([q.Numerator.X, q.Numerator.Y, q.Numerator.Z, q.Weight]);
        }
        await SplineSpaceTests.Match(weights.ToArray(), native["restricted-controls"], "cropped control net");
        var chart = new FormFillChart(cut);
        var samples = new List<double>();
        foreach (var (u, v) in new[] { (3d, 0d), (3.5, .5), (4.8, 1.7), (5d, 2d) })
        {
            var point = chart.EvaluatePoint(new(u, v));
            samples.AddRange(Coordinates(point));
            var (_, du, dv) = cut.EvaluateWithDerivatives(u, v);
            var (original, expectedU, expectedV) = surface.EvaluateWithDerivatives(u, v);
            await SplineSpaceTests.Match(Coordinates(point), Coordinates(original), "preserved position");
            await SplineSpaceTests.Match(Coordinates(du), Coordinates(expectedU), "preserved U partial");
            await SplineSpaceTests.Match(Coordinates(dv), Coordinates(expectedV), "preserved V partial");
        }
        await SplineSpaceTests.Match(samples.ToArray(), native["restricted-corners"], "native cropped evaluation");
        await Assert.That(surface.DomainU).IsEqualTo((2d, 6d));
        await Assert.That(surface.DomainV).IsEqualTo((-1d, 3d));
    }

    [Test]
    public async Task Should_keep_tiny_charts_and_singular_corner_identity_and_reuse_the_projector()
    {
        var native = await ReadNative();
        var chart = new FormFillChart(Cylinder());
        var tangent = new Vector3d(0, 0, 2);
        await Assert.That(chart.TryEvaluateFrame(new(4, 1), tangent, out var leave, out var normal)).IsTrue();
        await SplineSpaceTests.Match([.. Coordinates(leave), .. Coordinates(normal)], native["cylinder-frame"], "native frame");
        var w = Math.Sqrt(.5);
        var query = new Point3d(1.02 * w, 1.02 * w, 1);
        await Assert.That(chart.TryProject(query, out var first)).IsTrue();
        await Assert.That(chart.TryProject(query, out var second)).IsTrue();
        await Assert.That(first).IsEqualTo(second);
        await SplineSpaceTests.Match([first.Parameters.X, first.Parameters.Y, .. Coordinates(first.Point), first.Distance],
            native["cylinder-project"], "projected rational cylinder witness");

        const double width = 1e-15;
        var tiny = new HomogeneousBSplineSurface(1, 1, Plane(Unit, 0).Surface.ControlPoints, [0, 0, width, width], [0, 0, 1, 1]);
        await Assert.That(FormFillChart.TryEvaluatePoint(tiny, new(width / 4, .1), out var inside)).IsTrue();
        await Assert.That(FormFillChart.TryEvaluatePoint(tiny, new(Math.BitIncrement(width), Math.BitIncrement(1)), out var endpoint)).IsTrue();
        await SplineSpaceTests.Match([.. Coordinates(inside), .. Coordinates(endpoint)], native["tiny-points"], "tiny domain and endpoint slack");
        await Assert.That(FormFillChart.TryEvaluatePoint(tiny, new(.1, .1), out _)).IsFalse();

        var controls = new HomogeneousPoint3d[6];
        for (var i = 0; i < 2; i++)
        for (var j = 0; j < 3; j++)
        {
            var t = j / 2d;
            controls[3 * i + j] = new(new(i + t, i * t + (j == 2 ? 1 : 0), i * t), 1);
        }
        var rounded = new HomogeneousBSplineSurface(1, 2, controls, [0, 0, 1, 1], [0, 0, 0, 1, 1, 1]);
        await Assert.That(native["singular-corner"].SequenceEqual([0d, 1d])).IsTrue();
        await Assert.That(FormFillChart.FindFirstSingularCorner(rounded)).IsEqualTo(SurfaceCorners.MinimumUMinimumV);
        await Assert.That(FormFillChart.FindFirstSingularCorner(Plane(Unit, 2).Surface)).IsEqualTo(SurfaceCorners.None);

        await Assert.That(native["chart-refusals"].All(value => value == 1)).IsTrue();
        var many = Enumerable.Range(0, 18).Select(i => i / 17d).ToArray();
        await Assert.That(() => FormFillChart.GetKnotCells(many, many, Unit)).Throws<ArgumentException>();
        await Assert.That(() => new FormFillTrim([default, new(1, 0), new(double.PositiveInfinity, 1)])).Throws<ArgumentException>();
        await Assert.That(() => FormFillChart.Restrict(chart.Surface, new(1, 0, 5, 2))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormFillChart.GetQuarters(new(1, 0, Math.BitIncrement(1), 1))).Throws<ArithmeticException>();
        await Assert.That(chart.TryEvaluateFrame(new(Math.BitDecrement(2), 1), tangent, out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_measure_in_both_directions_and_retain_ordered_distinct_guide_targets()
    {
        var native = await ReadNative();
        var source = Plane(Unit, 2);
        var trim = FormFillTrim.FromRectangle(Unit);
        var guides = source.GetGuides(trim, Unit);
        await SplineSpaceTests.Match(guides.SelectMany(Coordinates).ToArray(), native["guides"], "native interior guide order");
        var target = new Point3d(.123, .321, 2);
        var other = new Point3d(.682, .261, 2);
        var updated = FormFillChart.AppendGuides(guides, [new(1, guides[0]), new(.5, target), new(.4, target), new(.3, other)], .05, 50);
        await SplineSpaceTests.Match([updated.Length, .. Coordinates(updated[^1])], native["updated-guides"], "guide deduplication and limit");
        await Assert.That(updated.AsSpan(0, guides.Length).SequenceEqual(guides)).IsTrue();

        var measure = source.Measure(trim, Unit, [Plane(Unit, 2.001)]);
        var sorted = measure.Misses.Zip(measure.Misses.Skip(1)).All(p => p.First.Distance >= p.Second.Distance);
        await SplineSpaceTests.Match([measure.WorstDistance, measure.Misses.Length, sorted ? 1 : 0], native["measured-plane"], "planar sampled bidirectional gap");
        await Assert.That(measure.WorstDistance).IsEqualTo(.001).Within(1e-12);
        await Assert.That(measure.Misses.All(m => Math.Abs(m.SourcePoint.Z - 2) < 1e-13)).IsTrue();
    }

    [Test]
    public async Task Should_qualify_the_concave_atlas_and_reject_outside_reverse_witnesses()
    {
        var native = await ReadNative();
        var source = Plane(Large, 2);
        var trim = NotchedTrim();
        var guides = source.GetGuides(trim, Large);
        await SplineSpaceTests.Match(guides.SelectMany(Coordinates).ToArray(), native["concave-guides"], "trimmed guide grid");
        var measure = source.Measure(trim, Large, [Plane(new(0, 0, 1, 2), 2.002), Plane(new(1, 0, 2, 1), 2.002)]);
        await SplineSpaceTests.Match([measure.WorstDistance, measure.Misses.Length], native["concave-measure"], "concave two-patch atlas");
        await Assert.That(native["fit-refusals"].All(value => value == 1)).IsTrue();
        await Assert.That(() => source.Measure(trim, Large, [Plane(Large, 2.002)])).Throws<ArithmeticException>();
        await Assert.That(() => FormFillChart.AppendGuides(guides, [], .05, 65)).Throws<ArgumentException>();
        await Assert.That(() => FormFillChart.AppendGuides(guides, [new(double.NaN, default)], .05, 64)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_retry_after_a_measured_miss_and_stop_when_the_guide_budget_cannot_grow()
    {
        var native = await ReadNative();
        var source = Plane(Unit, 2);
        var trim = FormFillTrim.FromRectangle(Unit);
        var rounds = new List<double>();
        var fitted = source.TryFit<int>(trim, .0005, 64, guides =>
        {
            rounds.Add(guides.Length);
            return (rounds.Count, [Plane(Unit, rounds.Count == 1 ? 2.001 : 2.0001)]);
        }, out var candidate, out var distance);
        await Assert.That(fitted).IsTrue();
        await SplineSpaceTests.Match([candidate, distance, .. rounds], native["fit-retry"], "guide-refined accepted fit");

        var attempts = 0;
        var missed = source.TryFit<int>(trim, .0005, 49, _ => (++attempts, [Plane(Unit, 2.001)]), out var rejected, out distance);
        await Assert.That(missed).IsFalse();
        await Assert.That(rejected).IsEqualTo(0);
        await SplineSpaceTests.Match([attempts, distance], native["fit-cap"], "stopped at the guide cap");
    }

    private static FormFillTrim NotchedTrim() => new([default, new(2, 0), new(2, 1), new(1, 1), new(1, 2), new(0, 2)]);

    private static double[] Flatten(Bounds2d domain) => [domain.Min.X, domain.Max.X, domain.Min.Y, domain.Max.Y];

    private static double[] Coordinates(Point3d p) => [p.X, p.Y, p.Z];

    private static double[] Coordinates(Vector3d p) => [p.X, p.Y, p.Z];

    private static FormFillChart Plane(Bounds2d domain, double z)
    {
        var (lo, hi) = (domain.Min, domain.Max);
        return new(new(1, 1, [new(new(lo.X, lo.Y, z), 1), new(new(lo.X, hi.Y, z), 1),
                new(new(hi.X, lo.Y, z), 1), new(new(hi.X, hi.Y, z), 1)],
            [lo.X, lo.X, hi.X, hi.X], [lo.Y, lo.Y, hi.Y, hi.Y]));
    }

    private static HomogeneousBSplineSurface Cylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(new(1, 0, 0), 1), new(new(1, 0, 2), 1),
                new(new(w, w, 0), w), new(new(w, w, 2 * w), w), new(new(0, 1, 0), 1), new(new(0, 1, 2), 1)],
            [2, 2, 2, 6, 6, 6], [-1, -1, 3, 3]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_fill_chart", "TEDTOOLKIT_FORM_FILL_CHART_REFERENCE");
}
