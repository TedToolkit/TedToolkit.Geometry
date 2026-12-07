using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableCurveCrossingTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Checks the pinned spatial segment crossing and a parallel pair with no contact.</summary>
    [Test]
    public async Task Should_find_the_segment_pair_halfway_in_space()
    {
        var a = new SegmentRecord(default, new(10, 0, 0));
        var b = new SegmentRecord(new(5, -5, 0), new(5, 5, 0));

        var found = CurveOperations.FindCrossings(a, b, tolerance: Tolerance);
        await Assert.That(found.Length).IsEqualTo(1);
        await AssertCrossing(found[0], .5, .5, new(5, 0, 0), new(5, 0, 0));
        var parallel = new SegmentRecord(new(0, 1, 0), new(10, 1, 0));
        await Assert.That(CurveOperations.FindCrossings(a, parallel, tolerance: Tolerance)).IsEmpty();
    }

    /// <summary>Checks orthographic crossings retain both spatial points for axial and oblique look directions.</summary>
    [Test]
    [Arguments(0d, 0d, -2d)]
    [Arguments(1d, 2d, -2d)]
    [Arguments(0d, 0d, -2e-6)]
    public async Task Should_keep_separate_depths_after_a_projected_crossing(double x, double y, double z)
    {
        var a = new SegmentRecord(default, new(10, 0, 0));
        var shift = -3 / Math.Abs(z);
        var p = new Coordinate3(5 + shift * x, shift * y, shift * z);
        var b = new SegmentRecord(new(p.X, p.Y - 5, p.Z), new(p.X, p.Y + 5, p.Z));

        await Assert.That(CurveOperations.FindCrossings(a, b, tolerance: Tolerance)).IsEmpty();
        var found = CurveOperations.FindCrossings(a, b, new(x, y, z), Tolerance);
        await Assert.That(found.Length).IsEqualTo(1);
        await AssertCrossing(found[0], .5, .5, new(5, 0, 0), p);
    }

    /// <summary>Checks that discovery on both sides of a closed conic seam contributes one crossing.</summary>
    [Test]
    public async Task Should_report_the_first_circle_seam_parameter()
    {
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 5);
        var diameter = new SegmentRecord(new(-10, 0, 0), new(10, 0, 0));

        var found = CurveOperations.FindCrossings(circle, diameter, tolerance: Tolerance);
        await Assert.That(found.Length).IsEqualTo(2);
        await AssertCrossing(found[0], 0, .75, new(5, 0, 0), new(5, 0, 0));
        await AssertCrossing(found[1], Math.PI, .25, new(-5, 0, 0), new(-5, 0, 0));
    }

    /// <summary>Checks the nonlinear angle chart within two rational conic spans and preservation of projected depth.</summary>
    [Test]
    public async Task Should_report_the_authored_angle_inside_the_spans_of_an_ellipse()
    {
        const double angle = .31;
        var (sin, cos) = Math.SinCos(angle);
        var p = new Coordinate3(5 * cos, 2 * sin, 0);
        var ellipse = new EllipseRecord(default, new(1, 0, 0), new(0, 1, 0), 5, 2);
        var diameter = new SegmentRecord(new(-2 * p.X, -2 * p.Y, 3), new(2 * p.X, 2 * p.Y, 3));

        var found = CurveOperations.FindCrossings(ellipse, diameter, new(0, 0, 1), Tolerance);
        await Assert.That(found.Length).IsEqualTo(2);
        await AssertCrossing(found[0], angle, .75, p, new(p.X, p.Y, 3));
        await AssertCrossing(found[1], angle + Math.PI, .25, new(-p.X, -p.Y, 0), new(-p.X, -p.Y, 3));
    }

    /// <summary>Checks the pinned two-root cubic against the visible positions and exact authored knot parameters.</summary>
    [Test]
    public async Task Should_return_both_cubic_crossings_in_the_authored_knot_range()
    {
        var spline = new SplineCurveRecord(3, [default, new(3, 4, 0), new(7, 4, 0), new(10, 0, 0)],
            [2, 2, 2, 2, 5, 5, 5, 5], []);
        var line = new SegmentRecord(new(-1, 1, 0), new(11, 1, 0));

        var found = CurveOperations.FindCrossings(spline, line, tolerance: Tolerance);
        await Assert.That(found.Length).IsEqualTo(2);
        var rootGap = Math.Sqrt(2d / 3);
        await AssertCubicRoot(found[0], (1 - rootGap) / 2);
        await AssertCubicRoot(found[1], (1 + rootGap) / 2);
    }

    /// <summary>Checks that the start of a reversed overlap uses the paired second parameter and original position.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_paired_start_of_a_reversed_overlap(bool projected)
    {
        var depth = projected ? 3d : 0;
        var a = new SegmentRecord(default, new(10, 0, 0));
        var b = new SegmentRecord(new(8, 0, depth), new(2, 0, depth));
        Coordinate3? along = projected ? new Coordinate3(0, 0, 1) : null;

        var found = CurveOperations.FindCrossings(a, b, along, Tolerance);
        await Assert.That(found.Length).IsEqualTo(1);
        await AssertCrossing(found[0], .2, 1, new(2, 0, 0), new(2, 0, depth));
    }

    /// <summary>Checks comparison-space deduplication keeps the earliest source depth and both distinct crossings.</summary>
    [Test]
    public async Task Should_deduplicate_repeated_vision_contacts_by_both_projected_points()
    {
        var a = new PolylineRecord([new(-2, 0, 0), new(2, 0, 0), new(2, 2, 2),
            new(-2, 2, 2), new(-2, 0, 3), new(2, 0, 3)]);
        var b = new SegmentRecord(new(0, -1, 7), new(0, 3, 7));

        var found = CurveOperations.FindCrossings(a, b, new(0, 0, 1), Tolerance);
        await Assert.That(found.Length).IsEqualTo(2);
        await AssertCrossing(found[0], .5, .25, default, new(0, 0, 7));
        await AssertCrossing(found[1], 2.5, .75, new(0, 2, 2), new(0, 2, 7));
    }

    /// <summary>Retains a projected endpoint crossing after cancellation of a large oblique depth.</summary>
    [Test]
    public async Task Should_keep_a_crossing_with_large_oblique_separation_along_the_view_direction()
    {
        var depth = new Coordinate3(7e10, 19e10, 20e10);
        var a = new SegmentRecord(default, new(5, 0, 0));
        var b = new SegmentRecord(depth, depth with { Y = depth.Y + 5 });

        var found = CurveOperations.FindCrossings(a, b, new(7, 19, 20), Tolerance);
        await Assert.That(found.Length).IsEqualTo(1);
        await AssertCrossing(found[0], 0, 0, default, depth);
    }

    /// <summary>Joins two consecutive overlap spans before selecting the paired start, in either traversal direction.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_report_one_start_for_continuous_linear_overlap_across_a_knot(bool projected, bool reversed)
    {
        var depth = projected ? 3d : 0;
        var a = new PolylineRecord([default, new(5, 0, 0), new(10, 0, 0)]);
        var left = new Coordinate3(2, 0, depth);
        var right = new Coordinate3(8, 0, depth);
        var b = reversed ? new SegmentRecord(right, left) : new SegmentRecord(left, right);
        Coordinate3? along = projected ? new Coordinate3(0, 0, 1) : null;

        var found = CurveOperations.FindCrossings(a, b, along, Tolerance);
        await Assert.That(found.Length).IsEqualTo(1);
        await AssertCrossing(found[0], .4, reversed ? 1 : 0, new(2, 0, 0), left);
    }

    /// <summary>Preserves both overlap starts at a full knot with a spatial break, even if the projected traces meet.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(2d)]
    public async Task Should_preserve_projected_overlap_blocks_on_either_side_of_a_spatial_break(double projectedGap)
    {
        const double depth = 1e10;
        const double otherDepth = depth + .0001;
        var nextX = 5 + projectedGap;
        var a = new SplineCurveRecord(1, [new(0, 0, depth), new(5, 0, depth), new(nextX, 0, otherDepth),
            new(10, 0, otherDepth)], [0, 0, 1, 1, 2, 2], []);
        var b = new SegmentRecord(new(2, 0, depth + 7), new(8, 0, depth + 7));

        var found = CurveOperations.FindCrossings(a, b, new(0, 0, 1), Tolerance);
        await Assert.That(found.Length).IsEqualTo(2);
        await AssertCrossing(found[0], .4, 0, new(2, 0, depth), new(2, 0, depth + 7));
        await AssertCrossing(found[1], 1, (nextX - 2) / 6, new(nextX, 0, otherDepth), new(nextX, 0, depth + 7));
    }

    /// <summary>Checks public refusal of invalid tolerances and directions before normalizing the look vector.</summary>
    [Test]
    public async Task Should_refuse_malformed_queries_and_effectively_zero_projection_directions()
    {
        var a = new SegmentRecord(default, new(10, 0, 0));
        var b = new SegmentRecord(new(5, -5, 0), new(5, 5, 0));
        foreach (var tolerance in new[] { 0, -1, double.NaN, double.PositiveInfinity })
        {
            Action query = () => CurveOperations.FindCrossings(a, b, tolerance: tolerance);
            await Assert.That(query).Throws<ArgumentOutOfRangeException>();
        }

        foreach (var direction in new Coordinate3[]
                 {
                     default, new(0, 0, 1e-6), new(0, 0, 1e-8), new(double.NaN, 0, 1), new(1e9 + 1, 0, 0),
                 })
        {
            Action query = () => CurveOperations.FindCrossings(a, b, direction, Tolerance);
            await Assert.That(query).Throws<ArgumentException>();
        }
    }

    private static async Task AssertCubicRoot(CurveCrossingRecord result, double t)
    {
        var u = 1 - t;
        var x = 9 * u * u * t + 21 * u * t * t + 10 * t * t * t;
        var point = new Coordinate3(x, 1, 0);
        await AssertCrossing(result, 2 + 3 * t, (x + 1) / 12, point, point);
    }

    private static async Task AssertCrossing(CurveCrossingRecord result, double a, double b, Coordinate3 onA,
        Coordinate3 onB)
    {
        await Assert.That(result.A).IsEqualTo(a).Within(1e-7);
        await Assert.That(result.B).IsEqualTo(b).Within(1e-7);
        await Assert.That(Distance(result.OnA, onA)).IsLessThan(Tolerance);
        await Assert.That(Distance(result.OnB, onB)).IsLessThan(Tolerance);
    }

    private static double Distance(Coordinate3 a, Coordinate3 b) =>
        double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
