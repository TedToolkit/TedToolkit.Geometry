using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableCurvePlaneSectionTests
{
    private const double Tolerance = 1e-7;
    private static readonly FrameRecord Xy = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly FrameRecord Xz = new(default, new(1, 0, 0), new(0, 0, -1));

    /// <summary>Checks pinned line contacts at either interval endpoint and in its interior.</summary>
    [Test]
    [Arguments(-2d, 0d, 1d)]
    [Arguments(0d, -2d, -1d)]
    [Arguments(-2d, 2d, 0d)]
    public async Task Should_keep_inclusive_line_contacts(double firstY, double lastY, double expectedX)
    {
        // solidcore-ops/src/curve.rs::plane_crossings_keep_line_endpoints_and_refuse_hostile_inputs
        var line = new SegmentRecord(new(-1, firstY, 0), new(1, lastY, 0));
        var section = CurveOperations.FindPlaneSection(line, 0, 1, Xz);
        await Assert.That(section.IsInPlane).IsFalse();
        await Assert.That(section.InPlane).IsEmpty();
        await Assert.That(section.Points.SequenceEqual([new Coordinate2(expectedX, 0)])).IsTrue();
        await Assert.That(CurveOperations.FindPlaneCrossings(line, 0, 1, Xz).SequenceEqual(section.Points)).IsTrue();
    }

    /// <summary>Checks that a continued line uses its authored affine parameter and projects onto the supplied axes.</summary>
    [Test]
    public async Task Should_use_the_unbounded_line_chart_and_preserve_the_plane_axes()
    {
        const double axisLength = 1 + 5e-9;
        var chart = new FrameRecord(new(1, 2, 0), new(0, axisLength, 0), new(-1, 0, 0));
        var line = new SegmentRecord(new(4, 7, 1), new(4, 7, 2));
        var hits = CurveOperations.FindPlaneCrossings(line, -2, 0, chart);
        await Assert.That(hits.Length).IsEqualTo(1);
        await Assert.That(hits[0].X).IsEqualTo(5 * axisLength).Within(1e-12);
        await Assert.That(hits[0].Y).IsEqualTo(-3d).Within(1e-12);
        await Assert.That(CurveOperations.FindPlaneCrossings(line, 0, 1, chart)).IsEmpty();

        // A zero-length interval is a point query. The crossing at t = -1 is isolated.
        var atomic = CurveOperations.FindPlaneSection(line, -1, -1, chart);
        await Assert.That(atomic.IsInPlane).IsFalse();
        await Assert.That(atomic.Points.SequenceEqual(hits)).IsTrue();
    }

    /// <summary>Checks the retained parameter interval after a near-parallel line's projected endpoints are dropped back to the line.</summary>
    [Test]
    public async Task Should_keep_only_the_dropped_interval_of_a_near_parallel_line()
    {
        // Analytic specialization of surface/plane/p1.rs::global_line_intersect_with_base.
        const double firstZ = 5e-6;
        const double lastZ = 5.5e-6;
        const double rise = lastZ - firstZ;
        var line = new SegmentRecord(new(0, 0, firstZ), new(1, 0, lastZ));
        var expectedEnd = 1 - lastZ * rise / (1 + rise * rise);
        var section = CurveOperations.FindPlaneSection(line, 0, 1, Xy);
        await Assert.That(section.IsInPlane).IsFalse();
        await Assert.That(section.Points).IsEmpty();
        await Assert.That(section.InPlane.Length).IsEqualTo(1);
        var part = section.InPlane[0];
        await Assert.That(part.Interval.Start).IsEqualTo(0d);
        await Assert.That(part.Interval.End).IsEqualTo(expectedEnd).Within(2e-15);
        await Assert.That(part.Start).IsEqualTo(line.Start);
        await Assert.That(part.End.X).IsEqualTo(expectedEnd).Within(2e-15);
        await Assert.That(part.End.Z).IsEqualTo(firstZ + expectedEnd * rise).Within(1e-17);

        var flat = line with { End = line.End with { Z = firstZ } };
        await Assert.That(CurveOperations.FindPlaneSection(flat, 0, 1, Xy).IsInPlane).IsTrue();
    }

    /// <summary>Checks canonical axes for coplanar line projection and raw axes for returned isolated coordinates.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_the_canonical_plane_axes_only_for_solving(bool skewed)
    {
        const double roundoff = 4e-9;
        var plane = skewed ? Xy with { YAxis = new(roundoff, 1, 0) } : Xy with { XAxis = new(1 + roundoff, 0, 0) };
        var line = new SegmentRecord(new(1e6, 0, 0), new(1e6, 1, 0));
        var section = CurveOperations.FindPlaneSection(line, 0, 1, plane);
        await Assert.That(section.IsInPlane).IsTrue();
        await Assert.That(section.Points).IsEmpty();
        await Assert.That(section.InPlane).IsEmpty();

        var crossing = new SegmentRecord(new(1e6, .25, -1), new(1e6, .25, 1));
        var hits = CurveOperations.FindPlaneCrossings(crossing, 0, 1, plane);
        await Assert.That(hits.Length).IsEqualTo(1);
        await Assert.That(hits[0].X).IsEqualTo(skewed ? 1e6 : 1e6 * (1 + roundoff)).Within(1e-9);
        await Assert.That(hits[0].Y).IsEqualTo(skewed ? .25 + 1e6 * roundoff : .25).Within(1e-12);
    }

    /// <summary>Checks the native plane chart boundary for transverse and zero-width line sections.</summary>
    [Test]
    [Arguments(1_234_566d, true)]
    [Arguments(1_234_567d, true)]
    [Arguments(1_234_567d + 5e-6, true)]
    [Arguments(1_234_567d + 2e-5, false)]
    [Arguments(2e6, false)]
    public async Task Should_measure_line_contacts_to_the_clamped_plane_chart(double x, bool meets)
    {
        // Plane::global_line_intersect_with_base and the degenerate line's Plane::drop_point_fast path.
        var line = new SegmentRecord(new(x, 0, -1), new(x, 0, 1));
        var transverse = CurveOperations.FindPlaneSection(line, 0, 1, Xy);
        var atomic = CurveOperations.FindPlaneSection(line, .5, .5, Xy);
        foreach (var section in new[] { transverse, atomic })
        {
            await Assert.That(section.IsInPlane).IsFalse();
            await Assert.That(section.InPlane).IsEmpty();
            if (meets)
                await Assert.That(section.Points.SequenceEqual([new Coordinate2(x, 0)])).IsTrue();
            else
                await Assert.That(section.Points).IsEmpty();
        }
    }

    /// <summary>Distinguishes the pinned whole coplanar line and arc from a parallel arc that misses the plane.</summary>
    [Test]
    public async Task Should_distinguish_a_whole_coplanar_interval_from_a_miss()
    {
        // solidcore-ops/src/curve.rs::plane_section_tells_a_curve_in_the_plane_from_one_that_crosses_it
        var flat = new SegmentRecord(default, new(40, 3, 0));
        var tilted = new SegmentRecord(default, new(40, 3, 1));
        var circle = new CircleRecord(new(5, 0, 0), Xy.XAxis, Xy.YAxis, 10);
        foreach (var section in new[]
                 {
                     CurveOperations.FindPlaneSection(flat, 0, 1, Xy),
                     CurveOperations.FindPlaneSection(circle, .3, Math.PI, Xy),
                 })
        {
            await Assert.That(section.IsInPlane).IsTrue();
            await Assert.That(section.Points).IsEmpty();
            await Assert.That(section.InPlane).IsEmpty();
        }
        await Assert.That(CurveOperations.FindPlaneCrossings(flat, 0, 1, Xy)).IsEmpty();
        await Assert.That(CurveOperations.FindPlaneCrossings(tilted, 0, 1, Xy).SequenceEqual([default(Coordinate2)])).IsTrue();
        var miss = CurveOperations.FindPlaneSection(circle with { Center = new(5, 0, 1) }, .3, Math.PI, Xy);
        await Assert.That(miss.IsInPlane).IsFalse();
        await Assert.That(miss.Points).IsEmpty();
        await Assert.That(miss.InPlane).IsEmpty();
    }

    /// <summary>Checks native semicircle secants, a single tangency, and a trimmed miss in the plane chart.</summary>
    [Test]
    [Arguments(6d, 2, 8d)]
    [Arguments(10d, 1, 0d)]
    [Arguments(11d, 0, 0d)]
    public async Task Should_order_transverse_conic_hits_and_count_a_tangent_once(double height, int count, double firstX)
    {
        // solidcore/src/intersect/api_intersectors.rs::curve_plane_crossings_find_interior_contacts_but_not_coplanar_ranges
        var circle = new CircleRecord(default, Xy.XAxis, Xy.YAxis, 10);
        var plane = Xz with { Origin = new(0, height, 0) };
        var hits = CurveOperations.FindPlaneCrossings(circle, 0, Math.PI, plane);
        await Assert.That(hits.Length).IsEqualTo(count);
        for (var index = 0; index < count; index++)
        {
            await Assert.That(hits[index].X).IsEqualTo(index == 0 ? firstX : -firstX).Within(Tolerance);
            await Assert.That(hits[index].Y).IsEqualTo(0d).Within(Tolerance);
        }
    }

    /// <summary>Checks both clipped endpoints, earliest seam order, and a wrapped ellipse interval in radians.</summary>
    [Test]
    public async Task Should_keep_conic_endpoint_order_across_the_seam()
    {
        // solidcore/src/intersect/api_intersectors.rs::curve_plane_crossings_include_both_arc_ends_and_respect_the_interval
        var circle = new CircleRecord(default, Xy.XAxis, Xy.YAxis, 10);
        foreach (var end in new[] { Math.PI, Math.Tau })
        {
            var hits = CurveOperations.FindPlaneCrossings(circle, 0, end, Xz);
            await Assert.That(hits.Length).IsEqualTo(2);
            await Assert.That(hits[0].X).IsEqualTo(10d).Within(Tolerance);
            await Assert.That(hits[1].X).IsEqualTo(-10d).Within(Tolerance);
        }
        await Assert.That(CurveOperations.FindPlaneCrossings(circle, .1, Math.PI - .1, Xz)).IsEmpty();

        var ellipse = new EllipseRecord(default, Xy.XAxis, Xy.YAxis, 10, 5);
        var wrapped = CurveOperations.FindPlaneCrossings(ellipse, Math.Tau + Math.PI, 2 * Math.Tau, Xz);
        await Assert.That(wrapped.Length).IsEqualTo(2);
        await Assert.That(wrapped[0].X).IsEqualTo(-10d).Within(Tolerance);
        await Assert.That(wrapped[1].X).IsEqualTo(10d).Within(Tolerance);
    }

    /// <summary>Checks the pinned quarter-turn snap on either side of its threshold and on a wrapped turn.</summary>
    [Test]
    [Arguments(0d, 8e-12, true)]
    [Arguments(0d, 2e-11, false)]
    [Arguments(Math.Tau, 8e-12, true)]
    [Arguments(Math.Tau, 2e-11, false)]
    public async Task Should_snap_a_conic_section_bound_to_the_kernel_quarter_turn(double turn, double start, bool snaps)
    {
        // from_parameters.rs::degrees uses an absolute 1e-9-degree quarter-turn window.
        var circle = new CircleRecord(default, Xy.XAxis, Xy.YAxis, 10);
        var hits = CurveOperations.FindPlaneCrossings(circle, turn + start, turn + 1, Xz);
        if (snaps)
            await Assert.That(hits.SequenceEqual([new Coordinate2(10, 0)])).IsTrue();
        else
            await Assert.That(hits).IsEmpty();
    }

    /// <summary>Checks that a genuine winding near the upper limit survives an invalid clamped seam candidate.</summary>
    [Test]
    public async Task Should_keep_the_in_range_conic_winding_after_a_clamped_candidate_misses()
    {
        const double radius = 1e9;
        const double start = 1;
        const double angle = start - 5e-13;
        var (sin, cos) = Math.SinCos(angle);
        var plane = Xz with { XAxis = new(cos, sin, 0) };
        var circle = new CircleRecord(default, Xy.XAxis, Xy.YAxis, radius);
        var hits = CurveOperations.FindPlaneCrossings(circle, start, start + Math.Tau, plane);
        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].X).IsEqualTo(-radius).Within(1e-5);
        await Assert.That(hits[1].X).IsEqualTo(radius).Within(1e-5);
        await Assert.That(hits.All(hit => hit.Y == 0)).IsTrue();
    }

    /// <summary>Checks the pinned partial polyline interval and its spatial endpoints after a portable round trip.</summary>
    [Test]
    public async Task Should_keep_coplanar_polyline_parts_in_vertex_index_parameters()
    {
        // solidcore-ops/src/curve.rs::plane_section_gives_the_parts_of_a_curve_lying_in_the_plane
        var polyline = new PolylineRecord([default, new(5, 0, 0), new(5, 0, 3), new(9, 0, 3)]);
        var section = CurveOperations.FindPlaneSection(polyline, 0, 3, Xy);
        var transported = JsonSerializer.Deserialize<CurvePlaneSectionRecord>(JsonSerializer.Serialize(section))!;
        await Assert.That(transported.IsInPlane).IsFalse();
        await Assert.That(transported.Points).IsEmpty();
        await Assert.That(transported.InPlane.SequenceEqual([new(new(0, 1), default, new(5, 0, 0))])).IsTrue();
        await Assert.That(CurveOperations.FindPlaneSection(polyline, .25, .75, Xy).IsInPlane).IsTrue();
    }

    /// <summary>Checks the two disjoint pinned flat cubic spans and their clipping in the original knot chart.</summary>
    [Test]
    public async Task Should_keep_both_coplanar_cubic_spans_in_order()
    {
        // solidcore-ops/src/curve.rs::plane_section_gives_the_parts_of_a_curve_lying_in_the_plane
        var bump = new SplineCurveRecord(3,
            [default, new(10, 0, 0), new(20, 0, 0), new(30, 0, 0), new(40, 0, 20),
                new(50, 0, 0), new(60, 0, 0), new(70, 0, 0), new(80, 0, 0)],
            [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 6, 6, 6], []);
        var whole = CurveOperations.FindPlaneSection(bump, 0, 6, Xy);
        await Assert.That(whole.IsInPlane).IsFalse();
        await Assert.That(whole.Points).IsEmpty();
        await Assert.That(whole.InPlane.Length).IsEqualTo(2);
        await Assert.That(whole.InPlane[0].Interval).IsEqualTo(new TrimIntervalRecord(0, 1));
        await Assert.That(whole.InPlane[1].Interval).IsEqualTo(new TrimIntervalRecord(5, 6));
        await Assert.That(whole.InPlane[0].Start).IsEqualTo(default(Coordinate3));
        await Assert.That(whole.InPlane[1].End).IsEqualTo(new Coordinate3(80, 0, 0));

        var clipped = CurveOperations.FindPlaneSection(bump, .5, 5.5, Xy);
        await Assert.That(clipped.Points).IsEmpty();
        await Assert.That(clipped.InPlane.Select(part => part.Interval)
            .SequenceEqual([new(.5, 1), new(5, 5.5)])).IsTrue();
    }

    /// <summary>Checks that shifting the knot chart preserves a later crossing near a coplanar range in parameter space.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(549_755_813_888d)]
    public async Task Should_keep_a_distinct_crossing_when_the_knot_origin_is_large(double offset)
    {
        // The last span crosses at offset + .625, past the coplanar range ending at offset + .25.
        var curve = new SplineCurveRecord(1, [default, new(1, 0, 0), new(2, 0, 1), new(4, 0, -1)],
            [offset, offset, offset + .25, offset + .50, offset + .75, offset + .75], []);
        var section = CurveOperations.FindPlaneSection(curve, offset, offset + .75, Xy);
        await Assert.That(section.IsInPlane).IsFalse();
        await Assert.That(section.InPlane.Length).IsEqualTo(1);
        await Assert.That(section.InPlane[0]).IsEqualTo(new CurvePlanePartRecord(new(offset, offset + .25), default, new(1, 0, 0)));
        await Assert.That(section.Points.SequenceEqual([new Coordinate2(3, 0)])).IsTrue();
    }

    /// <summary>Checks that a late return to a range endpoint's world position remains an isolated point.</summary>
    [Test]
    [Arguments(0, 3.375d)]
    [Arguments(1, 51d / 14d)]
    [Arguments(2, 51d / 14d)]
    public async Task Should_keep_the_return_to_the_start_of_an_earlier_coplanar_part(int representation, double crossingX)
    {
        // Analytic two-span adaptation of api_intersectors.rs::a_curve_partly_in_a_plane_gives_a_range_and_keeps_its_crossings.
        Coordinate3[] controls = [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0), new(4, 0, 2), new(4, 0, -2), default];
        double Weight(int i) => i is 4 or 5 ? 2 : 1;
        double[] knots = [2, 2, 2, 2, 4, 4, 4, 7, 7, 7, 7];
        CurveRecord curve = representation switch
        {
            0 => new SplineCurveRecord(3, [.. controls], [.. knots], []),
            1 => new SplineCurveRecord(3, [.. controls], [.. knots], [.. Enumerable.Range(0, controls.Length).Select(Weight)]),
            _ => new HomogeneousSplineCurveRecord(3, [.. controls.Select((point, i) =>
                new HomogeneousCoordinate3(new(point.X * Weight(i), point.Y * Weight(i), point.Z * Weight(i)), Weight(i)))], [.. knots]),
        };
        var section = CurveOperations.FindPlaneSection(curve, 2, 7, Xy);
        await Assert.That(section.IsInPlane).IsFalse();
        await Assert.That(section.InPlane.Length).IsEqualTo(1);
        await Assert.That(section.InPlane[0]).IsEqualTo(new CurvePlanePartRecord(new(2, 4), default, new(3, 0, 0)));
        await Assert.That(section.Points.Length).IsEqualTo(2);
        await Assert.That(section.Points[0].X).IsEqualTo(crossingX).Within(Tolerance);
        await Assert.That(section.Points[0].Y).IsEqualTo(0d).Within(Tolerance);
        await Assert.That(section.Points[1]).IsEqualTo(default(Coordinate2));
    }

    /// <summary>Checks invalid raw ranges, hostile frame data, and unsupported curve records at the public boundary.</summary>
    [Test]
    public async Task Should_refuse_invalid_plane_inputs_and_unsupported_curve_forms()
    {
        // solidcore-ops/src/curve.rs::plane_crossings_keep_line_endpoints_and_refuse_hostile_inputs
        var line = new SegmentRecord(new(-1, -2, 0), new(1, 2, 0));
        foreach (var (start, end) in new[] { (1d, 0d), (0d, double.NaN), (0d, double.PositiveInfinity) })
        {
            Action query = () => CurveOperations.FindPlaneCrossings(line, start, end, Xz);
            await Assert.That(query).Throws<ArgumentOutOfRangeException>();
        }
        foreach (var plane in new[]
                 {
                     Xy with { Origin = new(double.NaN, 0, 0) },
                     Xy with { XAxis = default },
                     Xy with { YAxis = Xy.XAxis },
                     Xy with { XAxis = new(double.PositiveInfinity, 0, 0) },
                     Xy with { Origin = new(1e9 + 1, 0, 0) },
                 })
        {
            Action query = () => CurveOperations.FindPlaneCrossings(line, 0, 1, plane);
            await Assert.That(query).Throws<ArgumentException>();
        }
        Action invalidLine = () => CurveOperations.FindPlaneSection(line with { Start = new(double.NaN, 0, 0) }, 0, 1, Xy);
        await Assert.That(invalidLine).Throws<ArgumentException>();
        var uv = new SplineCurve2dRecord(1, [default, new(1, 0)], [0, 0, 1, 1]);
        Action unsupported = () => CurveOperations.FindPlaneSection(uv, 0, 1, Xy);
        await Assert.That(unsupported).Throws<NotSupportedException>();

        var broken = new SplineCurveRecord(1, [default, new(1, 0, 0), new(2, 1, 0), new(3, 1, 0)],
            [0, 0, 1, 1, 2, 2], []);
        Action acrossBreak = () => CurveOperations.FindPlaneSection(broken, 0, 2, Xy);
        Action outsideKnots = () => CurveOperations.FindPlaneSection(broken, -.25, .5, Xy);
        await Assert.That(acrossBreak).Throws<NotSupportedException>();
        await Assert.That(outsideKnots).Throws<ArgumentOutOfRangeException>();
    }
}
