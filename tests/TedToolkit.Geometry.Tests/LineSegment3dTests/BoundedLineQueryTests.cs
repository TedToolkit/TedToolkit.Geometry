namespace TedToolkit.Geometry.Tests;

internal sealed class BoundedLineQueryTests
{
    /// <summary>Replays the closest-point parameter and distance on a finite interval of a scaled line.</summary>
    [Test]
    public async Task Should_clip_the_perpendicular_foot_before_measuring_distance()
    {
        var observations = await ReadReference();
        var line = new Line3d(new(10, -2, 3), new(4, 0, 0));
        foreach (var (name, point) in new (string, Point3d)[]
        {
            ("project-interior", new(18, 1, 7)), ("project-before", new(10, 1, 7)),
            ("project-after", new(26, 1, 7)), ("project-on-line", new(18, -2, 3)),
        })
        {
            var expected = observations[name];
            var result = line.ClosestPointTo(point, new(1, 3));
            await Assert.That(result.Parameter).IsEqualTo(expected[0]);
            await Assert.That(result.Point).IsEqualTo(new Point3d(expected[1], expected[2], expected[3]));
            await Assert.That(result.Distance).IsEqualTo(expected[4]).Within(1e-14);
        }

        var endpoint = line.ClosestPointTo(new(18, 1, 7), new(2));
        await Assert.That(endpoint.Parameter).IsEqualTo(2);
        await Assert.That(() => line.ClosestPointTo(default, ParameterInterval.Empty)).Throws<ArgumentOutOfRangeException>();

        // The natural projection is finite even when squaring the direction would overflow.
        var scale = Math.ScaleB(1, 530);
        var wide = new Line3d(new(-scale, 0, 0), new(scale, 0, 0));
        var scaled = wide.ClosestPointTo(new(scale / 2, 0, 3), new(1, 2));
        await Assert.That(scaled.Parameter).IsEqualTo(1.5);
        await Assert.That(scaled.Distance).IsEqualTo(3);
    }

    /// <summary>Checks native line inversion inside, at the bounds, and beyond the scaled zero.</summary>
    [Test]
    public async Task Should_invert_in_the_unclipped_parameter_and_classify_bounded_membership()
    {
        var observations = await ReadReference();
        var line = new Line3d(new(10, -2, 3), new(4, 0, 0));
        foreach (var (name, point) in new (string, Point3d)[]
        {
            ("invert-interior", new(18, -2, 3)), ("invert-endpoint", new(22, -2, 3)),
            ("invert-scaled-close", new(18, -2 + 1e-11, 3)), ("invert-away", new(18, -2 + 1e-8, 3)),
            ("invert-outside", new(26, -2, 3)),
        })
        {
            var expected = observations[name];
            var result = line.InvertPoint(point, new(1, 3));
            await Assert.That(result.Parameter).IsEqualTo(expected[0]);
            await Assert.That(result.IsOnCurve).IsEqualTo(expected[1] == 1);
        }
    }

    /// <summary>Checks the existing analytic solver against native bounded STEP point searches.</summary>
    [Test]
    public async Task Should_report_bounded_normal_hits_and_geometrically_consistent_farthest_endpoints()
    {
        var observations = await ReadReference();
        var line = new Line3d(new(10, -2, 3), new(4, 0, 0));
        var range = new ParameterInterval(1, 3);
        foreach (var (name, point, options) in new (string, Point3d, CurvePointSearchOptions)[]
        {
            ("step-normal-outside", new(26, -2, 3), new(CurvePointQuery.Normal)),
            ("step-intersect-close", new(18, -2, 3 + .125), new(CurvePointQuery.Intersect, .125)),
            ("step-intersect-away", new(18, -2, 3 + .25), new(CurvePointQuery.Intersect, .125)),
        })
        {
            var solutions = line.SolvePoint(point, options, range);
            var expected = observations[name];
            await Assert.That(solutions.Length).IsEqualTo((int)expected[0]);
            if (solutions.Length != 0)
            {
                await Assert.That(solutions[0].Parameters.Min).IsEqualTo(expected[1]);
                await Assert.That(solutions[0].Distance).IsEqualTo(expected[2]);
            }
        }

        var farthestPoint = new Point3d(10, -2, 3);
        var farthest = line.SolvePoint(farthestPoint, new(CurvePointQuery.Farthest), range).Single();
        var native = observations["step-farthest"];
        // The pinned native maximize branch selects the nearer endpoint when the distances differ.
        await Assert.That(native[1]).IsEqualTo(range.Min);
        await Assert.That(native[2]).IsEqualTo(line.Evaluate(range.Min).OffsetFrom(farthestPoint).Length);
        await Assert.That(farthest.Parameters.Min).IsEqualTo(range.Max);
        await Assert.That(farthest.Distance).IsGreaterThan(native[2]);
        await Assert.That(farthest.Point.OffsetFrom(farthestPoint).Length).IsEqualTo(farthest.Distance);

        var tie = line.SolvePoint(new(18, 1, 7), new(CurvePointQuery.Farthest), range);
        var nativeTie = observations["step-farthest-tie"];
        await Assert.That(tie.Length).IsEqualTo((int)nativeTie[0]);
        await Assert.That(tie[0].Parameters.Min).IsEqualTo(range.Min);
        await Assert.That(tie[1].Parameters.Min).IsEqualTo(range.Max);
        await Assert.That(tie[0].Distance).IsEqualTo(nativeTie[2]).Within(1e-14);
        await Assert.That(tie[1].Distance).IsEqualTo(nativeTie[4]).Within(1e-14);
    }

    /// <summary>Checks conservative box rejection for crossing, touching, collinear, parallel, and skew segments.</summary>
    [Test]
    public async Task Should_reject_only_strictly_separated_segment_bounds()
    {
        var observations = await ReadReference();
        var first = new LineSegment3d(default, new(4, 0, 0));
        const double tolerance = .125;
        foreach (var (name, second) in new (string, LineSegment3d)[]
        {
            ("cross", new(new(1, -1, 0), new(1, 1, 0))),
            ("touch", new(new(4, 0, 0), new(4, 1, 0))),
            ("overlap", new(new(2, 0, 0), new(5, 0, 0))),
            ("within", new(new(1, .0625, 0), new(3, .0625, 0))),
            ("at-tolerance", new(new(1, .125, 0), new(3, .125, 0))),
            ("apart", new(new(1, .25, 0), new(3, .25, 0))),
            ("skew-apart", new(new(2, -1, -.25), new(2, 1, -.25))),
        })
        {
            var expected = observations[name];
            await Assert.That(first.AreBoundsDisjoint(second, tolerance)).IsEqualTo(expected[0] == 1);
            await Assert.That(second.AreBoundsDisjoint(first, tolerance)).IsEqualTo(expected[1] == 1);
            if (expected[0] == 1)
                await Assert.That(first.Intersect(second, new Point3d[2], tolerance) == 0 && expected[2] == 0).IsTrue();
        }

        var skew = new LineSegment3d(new(0, 1, -1), new(3, 1, 1));
        var diagonal = new LineSegment3d(new(0, 0, 0), new(4, 4, 0));
        await Assert.That(diagonal.AreBoundsDisjoint(skew)).IsFalse();
        await Assert.That(diagonal.Intersect(skew, new Point3d[2])).IsEqualTo(0);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("line_queries", "TEDTOOLKIT_LINE_QUERIES_REFERENCE");
}
