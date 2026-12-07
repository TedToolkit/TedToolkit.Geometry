using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class ProfileRecognitionTests
{
    private const double QuarterWeight = .707106781186547524400844362104849039;
    private static readonly double Far = Math.ScaleB(1, 52);

    [Test]
    public async Task Should_require_a_common_circle_and_one_resolved_phase()
    {
        var center = new Point2d(1e12, -1e12);
        var path = new PlanarProfileLoop([Arc(0, Math.PI), Arc(3 * Math.PI, Math.PI)]);
        var distant = Math.ScaleB(1, 49);
        PlanarProfileLoop[] cases =
        [
            path, path.Reverse(), Rotate(path, 1),
            new([.. Enumerable.Range(0, 3).Select(i => Arc(100 + i * (Math.Tau / 3), Math.Tau / 3))]),
            new([Arc(distant, Math.PI), Arc(distant + Math.PI + .125, Math.PI)]),
            new([Arc(0, Math.PI), Arc(Math.PI, -Math.PI)]),
            new([Arc(0, Math.PI), Arc(Math.PI, Math.PI) with { Radius = Math.BitIncrement(10) }]),
            new([Arc(0, Math.Tau), Arc(Math.Tau, Math.Tau)]),
            new([Arc(1e20, Math.Tau)]), new([]), new([Arc(-100, Math.Tau)]), new([Arc(0, Math.Tau + 1e-13)]),
        ];
        var values = new List<double>();
        foreach (var loop in cases)
        {
            if (PlanarProfileOperations.RecognizeCircle(PlanarProfileConverter.ToRecord(loop)) is { } fit)
                values.AddRange([1, fit.Center.X, fit.Center.Y, fit.Radius]);
            else
                values.Add(0);
        }
        await Compare("profile-recognition-circles", values);
        ProfileArc Arc(double start, double sweep) => new(center, 10, start, sweep);
    }

    [Test]
    public async Task Should_read_only_one_directed_round_wall_winding()
    {
        Coordinate2[] ring = [new(2, 0), new(0, 2), new(-2, 0), new(0, -2)];
        Coordinate2[][] cases =
        [
            ring, [.. ring.Reverse()], [.. ring, .. ring], [ring[0], ring[1], ring[0], ring[3]],
            [ring[0], ring[2], ring[3]], [ring[1], ring[1], ring[2], ring[3]], [ring[0], ring[1]],
        ];
        await Compare("profile-recognition-winding",
            cases.Select(points => PlanarProfileOperations.GetRoundWallTurn(points, default) ?? 0).ToArray());
    }

    [Test]
    [Arguments("quarters")]
    [Arguments("quarters-inclined")]
    [Arguments("three")]
    [Arguments("four")]
    [Arguments("far")]
    [Arguments("inclined")]
    [Arguments("changed-weight")]
    [Arguments("changed-apex")]
    [Arguments("changed-vertex")]
    [Arguments("mixed")]
    [Arguments("twice")]
    [Arguments("far-asymmetric")]
    public async Task Should_use_one_original_support_for_all_ellipse_pieces(string name)
    {
        var three = Unequal(true);
        var four = Unequal(false);
        var q0 = (ProfileConic)three.Segments[0];
        var q1 = (ProfileConic)three.Segments[1];
        var asymmetric = Quarters(new(Far, Far), new(8, 0), new(0, 2));
        var corner = (ProfileConic)asymmetric.Segments[0];
        var loop = name switch
        {
            "quarters" => Quarters(new(3, -2), new(5, 0), new(0, 2)),
            "quarters-inclined" => Quarters(new(3, -2), new(4, 3), new(-1, 2)),
            "four" => four,
            "far" => Map(three, p => new(p.X + Far, p.Y + Far)),
            "inclined" => Map(four, p => new(3 * p.X - 4 * p.Y, 4 * p.X + 3 * p.Y)),
            "changed-weight" => new(three.Segments.SetItem(1, q1 with { Weight = Math.BitIncrement(q1.Weight) })),
            "changed-apex" => new(three.Segments.SetItem(0, q0 with { Apex = new(q0.Apex.X + 1e-8, q0.Apex.Y) })),
            "changed-vertex" => new(three.Segments.SetItem(0, q0 with { Last = new(q0.End.X + 1e-8, q0.End.Y) })),
            "mixed" => new(three.Segments.SetItem(1, q1.Reverse())),
            "twice" => new([.. three.Segments, .. three.Segments]),
            "far-asymmetric" => new(asymmetric.Segments.SetItem(0, corner with { First = new(corner.Start.X + 1, corner.Start.Y) })),
            _ => three,
        };
        var values = new List<double>();
        foreach (var direction in new[] { loop, loop.Reverse() })
        for (var i = 0; i < direction.Segments.Length; i++)
        {
            var geometry = Rotate(direction, i);
            var record = PlanarProfileConverter.ToRecord(geometry);
            if (PlanarProfileOperations.RecognizeEllipse(record) is { } fit)
                values.AddRange([1, fit.Center.X, fit.Center.Y, fit.MajorSemiAxis.X, fit.MajorSemiAxis.Y, fit.AxisRatio]);
            else
                values.Add(0);
        }
        await Compare($"profile-recognition-ellipse-{name}", values);
    }

    [Test]
    [Arguments("w02")]
    [Arguments("w05")]
    [Arguments("w08")]
    [Arguments("reverse")]
    [Arguments("quarter")]
    [Arguments("near-parabolic")]
    [Arguments("hyperbolic")]
    [Arguments("lost-displacement")]
    [Arguments("degenerate")]
    public async Task Should_recover_directed_ellipse_arc_parameters_or_refuse_conversion(string name)
    {
        var conic = name switch
        {
            "w02" => new ProfileConic(new(0, -2), new(4, 0), new(0, 2), .2),
            "w08" => new(new(0, -2), new(4, 0), new(0, 2), .8),
            "reverse" => new(new(0, 2), new(4, 0), new(0, -2), .5),
            "quarter" => new(new(8, -2), new(8, 0), new(3, 0), QuarterWeight),
            "near-parabolic" => new(new(1, 0), new(1, 1), new(0, 1), 1 - 1e-7),
            "hyperbolic" => new(new(1, 0), new(1, 1), new(0, 1), 1.2),
            "lost-displacement" => new(new(Far + 4, 0), new(Far + 4, 2), new(Far + 1, 2), QuarterWeight),
            "degenerate" => new(default, new(1, 0), new(2, 0), .5),
            _ => new(new(0, -2), new(4, 0), new(0, 2), .5),
        };
        var record = new ProfileConicRecord(new(conic.Start.X, conic.Start.Y), new(conic.Apex.X, conic.Apex.Y),
            new(conic.End.X, conic.End.Y), conic.Weight);
        if (PlanarProfileOperations.RecognizeEllipseArc(record) is not { } fit)
        {
            await Compare($"profile-recognition-conic-{name}", [0]);
            return;
        }
        var (center, major, ratio) = fit.Ellipse;
        await Compare($"profile-recognition-conic-{name}",
            [1, center.X, center.Y, major.X, major.Y, ratio, fit.StartAngleRadians, fit.EndAngleRadians]);
        await Assert.That(At(fit.StartAngleRadians).DistanceTo(conic.Start)).IsLessThan(1e-12);
        await Assert.That(At(fit.EndAngleRadians).DistanceTo(conic.End)).IsLessThan(1e-12);
        await Assert.That(At((fit.EndAngleRadians + fit.StartAngleRadians) * .5).DistanceTo(conic.Evaluate(.5))).IsLessThan(1e-12);

        Point2d At(double t) => center.Along(major, Math.Cos(t)).Along(new(-major.Y, major.X), ratio * Math.Sin(t));
    }

    [Test]
    public async Task Should_classify_exact_line_and_arc_loop_contacts()
    {
        const double tolerance = 1e-7;
        var arcLoop = new PlanarProfileLoop([.. Enumerable.Range(0, 4)
            .Select(i => new ProfileArc(default, 1, -i * (Math.PI / 2), -Math.PI / 2))]);
        var whole = Circle(default, 1);
        var inner = Rectangle(.5, -.5, .6, -.4);
        var outer = Rectangle(.8, -.8, .9, -.7);
        var square = Rectangle(0, 0, 10, 10);
        var split = Polygon([new(0, 0), new(4, 0), new(10, 0), new(10, 10), new(0, 10)]);
        var small = Rectangle(2, 2, 8, 8);
        (PlanarProfileLoop First, PlanarProfileLoop Second, double Tolerance)[] cases =
        [
            (inner, arcLoop, tolerance), (inner.Reverse(), arcLoop, tolerance), (outer, arcLoop, tolerance),
            (whole, arcLoop, tolerance), (arcLoop, whole, tolerance),
            (Circle(default, 1 + tolerance * .5), arcLoop, tolerance),
            (Circle(default, 1 + tolerance * 2), arcLoop, tolerance),
            (Circle(new(.8, 0), .5), arcLoop, tolerance), (Circle(new(.5, 0), .5), arcLoop, tolerance),
            (square, split, tolerance), (split.Reverse(), square, tolerance), (Rectangle(0, 0, 10, 5), square, tolerance),
            (small, square, tolerance), (square, small, tolerance),
            (Rectangle(-.3, 1, .3, 2), arcLoop, tolerance), (Rectangle(-.3, 1 + 2 * tolerance, .3, 2), arcLoop, tolerance),
            (Unequal(true), arcLoop, tolerance), (inner, arcLoop, 0), (inner, arcLoop, double.NaN),
            (new([]), arcLoop, tolerance),
        ];
        var values = new List<double>();
        foreach (var (first, second, distance) in cases)
        {
            var placement = PlanarProfileOperations.GetLoopPlacement(PlanarProfileConverter.ToRecord(first),
                PlanarProfileConverter.ToRecord(second), distance);
            values.Add(placement.HasValue ? (int)placement.Value : -1);
        }
        await Compare("profile-loop-placement", values);
    }

    [Test]
    public async Task Should_admit_the_native_recognition_segment_limit()
    {
        const int count = 200_000;
        var sweep = Math.Tau / count;
        var segments = Enumerable.Range(0, count).Select(i => new ProfileArcRecord(default, 1, i * sweep, sweep));
        var record = new PlanarProfileLoopRecord([.. segments]);
        var recognized = PlanarProfileOperations.RecognizeCircle(record);
        await Assert.That(recognized).IsEqualTo(new ProfileCircle(default, 1));
        var tooMany = record with { Segments = record.Segments.Add(record.Segments[0]) };
        await Assert.That(() => PlanarProfileOperations.RecognizeCircle(tooMany)).Throws<ArgumentException>();
    }

    private static PlanarProfileLoop Circle(Point2d center, double radius) => new([new ProfileArc(center, radius, 0, Math.Tau)]);

    private static PlanarProfileLoop Rectangle(double x0, double y0, double x1, double y1) =>
        Polygon([new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)]);

    private static PlanarProfileLoop Polygon(Point2d[] points) =>
        new([.. Enumerable.Range(0, points.Length).Select(i => new ProfileLine(points[i], points[(i + 1) % points.Length]))]);

    private static PlanarProfileLoop Rotate(PlanarProfileLoop loop, int start) =>
        new([.. loop.Segments.Skip(start), .. loop.Segments.Take(start)]);

    private static PlanarProfileLoop Quarters(Point2d center, Vector2d u, Vector2d v)
    {
        Vector2d[] axes = [u, v, -u, -v];
        return new([.. Enumerable.Range(0, 4).Select(i =>
        {
            var a = center.Along(axes[i], 1);
            var next = axes[(i + 1) % 4];
            return new ProfileConic(a, a.Along(next, 1), center.Along(next, 1), QuarterWeight);
        })]);
    }

    private static PlanarProfileLoop Unequal(bool three) => three
        ? new([new ProfileConic(new(15, 0), new(15, 40), new(-9, 16), .4472135954999579),
            new ProfileConic(new(-9, 16), new(-25, 0), new(-9, -16), .6),
            new ProfileConic(new(-9, -16), new(15, -40), new(15, 0), .4472135954999579)])
        : new([new ProfileConic(new(9, -16), new(25, 0), new(9, 16), .6),
            new ProfileConic(new(9, 16), new(0, 25), new(-9, 16), .8),
            new ProfileConic(new(-9, 16), new(-25, 0), new(-9, -16), .6),
            new ProfileConic(new(-9, -16), new(0, -25), new(9, -16), .8)]);

    private static PlanarProfileLoop Map(PlanarProfileLoop loop, Func<Point2d, Point2d> transform) =>
        new([.. loop.Segments.Cast<ProfileConic>().Select(conic =>
            new ProfileConic(transform(conic.Start), transform(conic.Apex), transform(conic.End), conic.Weight))]);

    private static async Task Compare(string key, IReadOnlyList<double> actual)
    {
        var expected = (await CurvatureSampleReference.Read())[key];
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(Math.Abs(actual[i] - expected[i])).IsLessThan(5e-13).Because($"observation {i}");
    }
}
