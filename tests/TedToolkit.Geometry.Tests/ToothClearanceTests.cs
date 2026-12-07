namespace TedToolkit.Geometry.Tests;

internal sealed class ToothClearanceTests
{
    private const ToothMaterialSide Inside = ToothMaterialSide.Inside;
    private const ToothMaterialSide Outside = ToothMaterialSide.Outside;

    [Test]
    public async Task Should_match_placed_boundaries_and_signed_gaps_with_the_native_witness()
    {
        var square = Bar(0, 0, 1, 1);
        var hole = Bar(-.1, -.1, 1.1, 1.1, Outside);
        var repeated = ToothBody.Create([new(0, 0), new(1, 0), new(1, 0), new(1, 1), new(0, 1)], Inside);
        var placed = square.Place(.4, new(2, -3));
        await Match("body-placements", [.. placed.Boundary.SelectMany(Coordinates)]);
        await Assert.That(placed.MaterialSide).IsEqualTo(Inside);
        ToothGap?[] gaps = [
            square.MeasureGap(square.Place(0, new(1.25, 0)), .5), square.MeasureGap(square.Place(0, new(1.3, 1.4)), 1),
            square.MeasureGap(square.Place(0, new(.9, .2)), .5), square.MeasureGap(square.Place(0, new(3, 0)), .5),
            square.MeasureGap(hole, .5), square.Place(0, new(.15, 0)).MeasureGap(hole, .5),
            repeated.MeasureGap(square.Place(0, new(1.3, 1.4)), 1), square.MeasureGap(hole, 1e5),
        ];
        await Match("square-gaps", [.. gaps.SelectMany(Describe)]);
        await Assert.That(gaps[3]).IsNull();
        await Assert.That(gaps[5]!.Value.Distance).IsEqualTo(-.05).Within(1e-12);
        await Assert.That(repeated.Boundary.Length).IsEqualTo(5);
    }

    [Test]
    public async Task Should_find_native_crossings_slivers_and_a_clipped_corner()
    {
        var across = Bar(-50, -1, 50, 1);
        var upright = Bar(-1, -50, 1, 50);
        var thin = Bar(-.002, -50, .002, 50);
        var corner = Bar(-1, -1, 1, 1).Place(Math.PI / 4, default);
        var top = Math.Sqrt(2) - .003;
        var wall = Bar(-80, top, 80, top + 5);
        var cases = new (ToothBody First, ToothBody Second, double Reach)[]
        {
            (across, upright, .3), (upright, across, 1), (across, upright, 5),
            (across, upright.Place(.077 * 17, new(3, .2)), .5), (across, thin, .5), (across, thin, 2), (corner, wall, 1),
            (across, upright, 1e-7),
        };
        var native = (await ReadNative())["crossing-gaps"];
        for (var i = 0; i < cases.Length; i++)
        {
            var (first, second, reach) = cases[i];
            var gap = first.MeasureGap(second, reach);
            await Assert.That(gap.HasValue).IsTrue();
            var actual = gap.GetValueOrDefault();
            await Assert.That(actual.Distance).IsEqualTo(native[4 * i + 1]).Within(1e-11);
            await Assert.That(actual.Distance < 0 && actual.Distance >= -reach - 1e-12).IsTrue();
            await Assert.That(Math.Min(BoundaryDistance(first, actual.At), BoundaryDistance(second, actual.At))).IsLessThan(1e-11);
        }
    }

    [Test]
    public async Task Should_distinguish_native_contact_from_a_small_overlap_or_clearance()
    {
        var left = Bar(-10, -1, 0, 1);
        var beside = Bar(0, -40, 3, 40);
        var corner = Bar(0, 1, 10, 3);
        var pointOnSide = Bar(-1, -1, 1, 1).Place(Math.PI / 4, new(Math.Sqrt(2), 0));
        ToothGap?[] gaps = [left.MeasureGap(beside, .25), left.MeasureGap(corner, .25), pointOnSide.MeasureGap(left, 3),
            left.MeasureGap(beside.Place(0, new(.0001, 0)), .25), left.MeasureGap(beside.Place(0, new(-.0001, 0)), .25)];
        await MatchDistances("touching-gaps", gaps);
        foreach (var contact in gaps[..3])
            await Assert.That(contact!.Value.Distance).IsEqualTo(0).Within(1e-12);
        await Assert.That(gaps[3]!.Value.Distance).IsGreaterThan(0);
        await Assert.That(gaps[4]!.Value.Distance).IsLessThan(0);
    }

    [Test]
    public async Task Should_treat_the_exterior_of_a_hole_as_material_within_reach()
    {
        var peg = Bar(-1, -1, 1, 1);
        var hole = Bar(-1.1, -1.1, 1.1, 1.1, Outside);
        var strip = Bar(1.5, -60, 1.8, 60);
        await MatchDistances("outside-material", [peg.MeasureGap(hole, .5), peg.Place(0, new(2.5, 0)).MeasureGap(hole, .5),
            strip.MeasureGap(hole, .5), Bar(30, -1, 32, 1).MeasureGap(hole, .5)]);
        await Assert.That(strip.MeasureGap(hole, .5)!.Value.Distance).IsEqualTo(-.4).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_bad_winding_coordinates_and_an_unresolvable_reach()
    {
        var square = Bar(0, 0, 1, 1);
        var native = (await ReadNative())["body-refusals"];
        await SplineSpaceTests.Match(Enumerable.Repeat(1d, 8).ToArray(), native, "body refusals");
        await CheckOutlineRefusal(() => ToothBody.Create([new(0, 0), new(0, 1), new(1, 1), new(1, 0)], Inside),
            ToothOutlineRefusal.NotCounterClockwise);
        await CheckOutlineRefusal(() => ToothBody.Create([new(2, 2), new(-1, -1), new(-1, 1), new(2, -2)], Inside),
            ToothOutlineRefusal.CrossesItself);
        await Assert.That(() => ToothBody.Create([new(1, 0), new(1, 1)], Inside)).Throws<ArgumentOutOfRangeException>();
        await CheckOutlineRefusal(() => ToothBody.Create([new(1, 0), new(double.NaN, 1), new(0, 1)], Inside),
            ToothOutlineRefusal.NonfiniteGeometry);
        await Assert.That(() => square.MeasureGap(square, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => square.MeasureGap(square, 1e-300)).Throws<ArgumentOutOfRangeException>();
        await CheckMeasurementRefusal(() => square.MeasureGap(square.Place(double.NaN, default), .5), ToothMeasurementRefusal.NonfiniteBoundary);
        await CheckMeasurementRefusal(() => square.Place(0, new(double.PositiveInfinity, 0)).MeasureGap(square, .5),
            ToothMeasurementRefusal.NonfiniteBoundary);
    }

    [Test]
    public async Task Should_match_eccentric_pair_placement_and_an_end_excluded_sweep()
    {
        var pair = EccentricPair();
        var (first, second) = pair.GetBodies();
        await Match("unplaced-pair", [.. first.Boundary.SelectMany(Coordinates), .. second.Boundary.SelectMany(Coordinates)]);
        double[] turns = [0, -.2, -.7];
        var positions = new List<double>();
        foreach (var turn in turns)
        {
            var (angle, axis) = pair.GetSecondPlacement(turn);
            positions.AddRange([angle, axis.X, axis.Y, .. Describe(pair.MeasureGapAt(turn, 1.5))]);
        }
        await Match("reverse-pair", positions.ToArray());
        var apart = pair with { Second = pair.Second with { Axis = new(500, 0) } };
        var partial = pair.MeasureSweep(0, .8, 5, .36);
        ToothGapSweep[] sweeps = [pair.MeasureSweep(-.2, .8, 5, 1.5), partial, pair.MeasureCycle(5, 1.5),
            pair.MeasureSweep(.15, .8, 1, 1.5), (pair with { CycleAngle = 0 }).MeasureCycle(7, 1.5),
            (pair with { CycleAngle = double.NaN }).MeasureCycle(7, 1.5), apart.MeasureCycle(3, .5)];
        await Match("pair-sweeps", [.. sweeps.SelectMany(Describe)]);
        await Assert.That(partial.Minimum.HasValue).IsTrue();
        await Assert.That(partial.MaximumDistance).IsNull();
        await Assert.That(sweeps[3].AngleAtMinimum).IsEqualTo(.15);
        await Assert.That(sweeps[^1].Minimum).IsNull();
    }

    [Test]
    public async Task Should_match_the_spline_clearance_under_angular_play()
    {
        var pair = SplinePair();
        const double play = .06 / 30;
        double[] phases = [0, .5 * play, 1.5 * play, Math.Tau / 20];
        var native = (await ReadNative())["spline-clearances"];
        for (var i = 0; i < phases.Length; i++)
        {
            var turned = pair with { SecondStartAngle = phases[i] };
            var sweep = turned.MeasureCycle(5, .5);
            await SplineSpaceTests.Match(Describe(sweep)[..4], native[(5 * i)..(5 * i + 4)], "spline clearance extrema");
            var at = turned.MeasureGapAt(sweep.AngleAtMinimum, .5);
            await Assert.That(at!.Value.Distance).IsEqualTo(sweep.Minimum!.Value.Distance).Within(1e-12);
        }
        await Assert.That((pair with { SecondStartAngle = 1.5 * play }).MeasureGapAt(0, .5)!.Value.Distance).IsLessThan(0);
    }

    [Test]
    public async Task Should_refuse_invalid_sweep_inputs_and_excessive_work_before_sampling()
    {
        var pair = EccentricPair();
        await Match("pair-refusals", Enumerable.Repeat(1d, 8).ToArray());
        await Assert.That(() => pair.MeasureSweep(0, 1, 0, .5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => pair.MeasureSweep(0, 1, 100_001, .5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => pair.MeasureSweep(0, double.NaN, 3, .5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => pair.MeasureGapAt(double.PositiveInfinity, .5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => pair.MeasureGapAt(0, -1)).Throws<ArgumentOutOfRangeException>();
        await CheckMeasurementRefusal(() => (pair with { SecondStartAngle = double.NaN }).MeasureGapAt(0, .5), ToothMeasurementRefusal.SecondPlacement);
        await CheckMeasurementRefusal(() => (pair with { First = pair.First with { Axis = new(1e6, 0) } }).MeasureGapAt(0, .5),
            ToothMeasurementRefusal.FirstAxis);
        await CheckMeasurementRefusal(() => SplinePair().MeasureSweep(0, 1, 100_000, .5), ToothMeasurementRefusal.TooManySweepSamples);
    }

    private static ToothPair EccentricPair() => new(
        new(Outline(Corners(-1, -1, 1, 1)), Inside, default), new(Outline(Corners(-.5, -.2, .5, .2)), Inside, new(2, 0)), -.35, .37, -.8);

    private static ToothPair SplinePair() => new InvoluteHubFit(.06, .5, .2, .3, .05)
        .CreatePair(new(1.5, 20, 30, .5, .85, 0, .4, 0), 1e-3);

    private static ToothOutline Outline(Point2d[] points) => ToothOutline.Create(1,
        [.. points.Select((p, i) => new ToothOutlinePiece.Line(p, points[(i + 1) % points.Length], ToothOutlineRole.Flank))], 1e-3);

    private static ToothBody Bar(double x0, double y0, double x1, double y1, ToothMaterialSide side = Inside) =>
        ToothBody.Create(Corners(x0, y0, x1, y1), side);

    private static Point2d[] Corners(double x0, double y0, double x1, double y1) => [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];

    private static double BoundaryDistance(ToothBody body, Point2d point)
    {
        var distance = double.PositiveInfinity;
        for (var i = 0; i < body.Boundary.Length; i++)
            distance = Math.Min(distance, ToothCurveSampling.DistanceToChord(point, body.Boundary[i], body.GetPoint(i + 1)));
        return distance;
    }

    private static async Task CheckMeasurementRefusal(Action action, ToothMeasurementRefusal reason)
    {
        var exception = await Assert.That(action).Throws<ToothMeasurementException>();
        await Assert.That(exception?.Reason).IsEqualTo(reason);
    }

    private static async Task CheckOutlineRefusal(Action action, ToothOutlineRefusal reason)
    {
        var exception = await Assert.That(action).Throws<ToothOutlineException>();
        await Assert.That(exception?.Reason).IsEqualTo(reason);
    }

    private static double[] Describe(ToothGap? value) => value is { } gap ? [1, gap.Distance, gap.At.X, gap.At.Y] : [0, 0, 0, 0];
    private static double[] Describe(ToothGapSweep sweep) => [sweep.Minimum.HasValue ? 1 : 0, sweep.Minimum?.Distance ?? 0,
        sweep.MaximumDistance.HasValue ? 1 : 0, sweep.MaximumDistance ?? 0, sweep.AngleAtMinimum];
    private static double[] Coordinates(Point2d point) => [point.X, point.Y];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("tooth_clearances", "TEDTOOLKIT_TOOTH_CLEARANCES_REFERENCE");

    private static async Task Match(string key, double[] actual) => await SplineSpaceTests.Match(actual, (await ReadNative())[key], key);

    private static async Task MatchDistances(string key, ToothGap?[] actual)
    {
        var values = (await ReadNative())[key];
        for (var i = 0; i < actual.Length; i++)
        {
            await Assert.That(actual[i].HasValue).IsEqualTo(values[4 * i] == 1);
            if (actual[i] is { } gap)
                await Assert.That(gap.Distance).IsEqualTo(values[4 * i + 1]).Within(1e-11);
        }
    }
}
