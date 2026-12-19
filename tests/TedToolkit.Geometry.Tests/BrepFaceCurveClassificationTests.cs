using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ClassifyFaceCurveTests
{
    /// <summary>Compares the interval partition and classifications with the fixed Rust trimmed-face query.</summary>
    [Test]
    [Arguments("crossing")]
    [Arguments("along")]
    [Arguments("reversed")]
    [Arguments("hole")]
    [Arguments("vertex-touch")]
    [Arguments("interior-graze")]
    public async Task Should_match_the_native_interval_classes(string name)
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var face = new BrepFaceId(0);
        var curve = ReadUvCurve(name);
        var trace = new CurveOnSurface(body.GetFace(face).Surface, curve);
        var row = (await ReadNativeClasses())[$"face-curve-classification-{name}"];

        var result = body.ClassifyFaceCurve(face, trace);

        await Assert.That(result.Intervals.Length).IsEqualTo((int)row[0]);
        for (var i = 0; i < result.Intervals.Length; i++)
        {
            var item = result.Intervals[i];
            var offset = 1 + i * 5;
            await Assert.That(item.Parameters.Min).IsEqualTo(row[offset]).Within(1e-7);
            await Assert.That(item.Parameters.Max).IsEqualTo(row[offset + 1]).Within(1e-7);
            await AssertStation(body, face, item.Start, row[offset + 2]);
            await AssertStation(body, face, item.Midpoint, row[offset + 3]);
            await AssertStation(body, face, item.End, row[offset + 4]);
            if (item.Midpoint.Classification.Location == BrepFacePointLocation.Edge)
            {
                var edge = item.Midpoint.Classification.Edge!.Value;
                var midpoint = trace.Evaluate(item.Midpoint.Parameter);
                var witness = body.ClosestPointOnEdge(edge, midpoint);
                await Assert.That(witness!.Value.Distance).IsLessThan(1e-10);
            }
        }
        if (name == "vertex-touch")
        {
            var contact = result.IsolatedContacts.ToArray().Single();
            await Assert.That(contact.Parameter).IsEqualTo(5).Within(1e-7);
            await Assert.That(contact.Classification.Vertex.HasValue).IsTrue();
        }
        else
        {
            await Assert.That(result.IsolatedContacts.IsEmpty).IsTrue();
        }
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNativeClasses() =>
        SolidCoreReference.ReadObservations("face_curve_classes", "TEDTOOLKIT_FACE_CURVE_CLASSES_REFERENCE");

    internal static async Task AssertStation(Brep body, BrepFaceId face, BrepFaceCurveStation station, double nativeCode)
    {
        // SolidCore point_classify returns Unknown for exterior UV on a successful query.
        // Use the native discriminant directly to keep Nothing and unrecognized classes distinct.
        var expected = nativeCode switch
        {
            100 => BrepFacePointLocation.Outside,
            102 => BrepFacePointLocation.Interior,
            103 => BrepFacePointLocation.Edge,
            104 => BrepFacePointLocation.Vertex,
            _ => throw new InvalidDataException($"Unexpected native face-curve class code {nativeCode}."),
        };
        await Assert.That(station.Classification.Location).IsEqualTo(expected);
        if (expected == BrepFacePointLocation.Outside)
        {
            await Assert.That(station.Classification.Edge).IsNull();
            await Assert.That(station.Classification.Vertex).IsNull();
            await Assert.That(body.ClassifyFaceUv(face, station.SurfaceParameters, 1e-6).Location).IsEqualTo(expected);
        }
    }

    /// <summary>Keeps a left-side vertex contact even when the right-side UV limit at that parameter lies inside the face.</summary>
    [Test]
    public async Task Should_classify_the_two_limits_at_a_positional_break()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var face = new BrepFaceId(0);
        var uv = BSplineCurve.FromControlNet(1, [new(.02, .12, 0), new(.08, .08, 0), new(.7, .2, 0), new(.8, .2, 0)],
            [0, 0, .5, .5, 1, 1]);
        var trace = new CurveOnSurface(body.GetFace(face).Surface, uv);

        var result = body.ClassifyFaceCurve(face, trace);

        await Assert.That(result.Intervals.Length).IsEqualTo(2);
        await Assert.That(result.Intervals[0].End.Classification.Location).IsEqualTo(BrepFacePointLocation.Vertex);
        await Assert.That(result.Intervals[1].Start.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
        var contact = result.IsolatedContacts.ToArray().Single();
        await Assert.That(contact.Parameter).IsEqualTo(.5);
        await Assert.That(contact.Side).IsEqualTo(SplineKnotSide.Left);
        await Assert.That(contact.SurfaceParameters).IsEqualTo(new Point2d(.08, .08));
    }

    /// <summary>Uses the supplied trace chart to reject UV coordinates that evaluation would clamp.</summary>
    [Test]
    public async Task Should_split_at_the_limits_of_a_narrower_chart()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var face = new BrepFaceId(0);
        var uv = new BSplineCurve(1, [new(0, .5, 0), new(1, .5, 0)], [-2, -2, 2, 2]);
        var trace = new CurveOnSurface(body.GetFace(face).Surface, uv, new(.25, .1, .75, .9));

        var result = body.ClassifyFaceCurve(face, trace);

        await Assert.That(result.Intervals.Length).IsEqualTo(3);
        await Assert.That(result.Intervals[1].Parameters.Min).IsEqualTo(-1).Within(1e-12);
        await Assert.That(result.Intervals[1].Parameters.Max).IsEqualTo(1).Within(1e-12);
        await Assert.That(result.Intervals[0].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(result.Intervals[1].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(result.Intervals[2].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Outside);
    }

    private static BSplineCurve ReadUvCurve(string name)
    {
        return name switch
        {
            "crossing" => new(1, [new(0, .75, 0), new(1, .25, 0)], [0, 0, 1, 1]),
            "along" => new(1, [new(0, .4, 0), new(1, .4, 0)], [0, 0, 1, 1]),
            "reversed" => new(1, [new(1, .4, 0), new(0, .4, 0)], [-2, -2, 3, 3]),
            "hole" => new(1, [new(.45, .5, 0), new(.55, .5, 0)], [0, 0, 1, 1]),
            "vertex-touch" => new(1, [new(.02, .12, 0), new(.08, .08, 0), new(.14, .04, 0)], [2, 2, 5, 8, 8]),
            _ => new(2, [new(.44, .36, 0), new(.5, .44, 0), new(.56, .36, 0)], [0, 0, 0, 1, 1, 1]),
        };
    }
}

internal sealed class TryClassifyFaceCurveTests
{
    // The 374713f0 query/face/p2.rs spatial replay uses the secants from
    // intersect/curve_class/p9.rs::a_tangential_touch_is_the_point_of_closest_approach.
    // The public analytic solve precedes the narrower test for an already paired range.
    [Test]
    [Arguments(2e-7)]
    [Arguments(5e-7)]
    [Arguments(1e-6)]
    [Arguments(2e-6)]
    [Arguments(5e-6)]
    [Arguments(1e-5)]
    public async Task Should_report_one_spatial_contact_across_a_shallow_circular_lens(double height)
    {
        var (body, face) = Top();
        var arc = Secant(height);
        await CheckShallowContact(Classify(body, face, arc), body, height);
        // The pinned box assigns the system zone to each edge and vertex.
        var zoned = WithContactEdgeTolerance(body, Brep.DefaultTolerance);
        await CheckShallowContact(Classify(zoned, face, arc), zoned, height);
        await CheckShallowContact(Classify(zoned, face, arc.Reverse()), zoned, height);
    }

    private static async Task CheckShallowContact(BrepFaceCurveClassification result, Brep body, double height)
    {
        await Assert.That(result.Intervals.Length).IsEqualTo(2);
        var first = result.Intervals[0];
        var second = result.Intervals[1];
        await Assert.That(first.Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(second.Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(first.End.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
        await Assert.That(first.End.Classification.Edge).IsEqualTo(body.ClosestEdgeTo(new(5, 0, 1))!.Value.Edge);
        await Assert.That(first.End.Parameter).IsEqualTo(.5).Within(1e-8);
        await Assert.That(first.End.SurfaceParameters.X).IsEqualTo(5d).Within(1e-9);
        await Assert.That(first.End.SurfaceParameters.Y).IsEqualTo(-height).Within(1e-12);
        await Assert.That(first.End.Side).IsEqualTo(SplineKnotSide.Left);
        await Assert.That(second.Start).IsEqualTo(first.End with { Side = SplineKnotSide.Right });
        await Assert.That(result.IsolatedContacts.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(5e-7)]
    [Arguments(5e-7 - 5e-12)]
    public async Task Should_accept_the_drop_at_the_requested_tolerance_and_within_its_scaled_zero(double tolerance)
    {
        const double height = 5e-7;
        var (body, face) = Top();
        var result = Classify(body, face, Secant(height), tolerance);
        await Assert.That(result.Intervals.Length).IsEqualTo(2);
        var contact = result.Intervals[0].End;
        await Assert.That(contact.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
        await Assert.That(contact.Parameter).IsEqualTo(.5).Within(1e-8);
        await Assert.That(contact.SurfaceParameters.Y).IsEqualTo(-height).Within(1e-12);
    }

    [Test]
    public async Task Should_reject_the_drop_outside_the_point_allowance_even_within_the_center_allowance()
    {
        // The drop at X = 5 has scaled zero 6e-12. Using the center at Y near 10 would allow 11e-12.
        const double height = 5e-7;
        var (body, face) = Top();
        await CheckCrossings(Classify(body, face, Secant(height), height - 8e-12), height);
    }

    [Test]
    public async Task Should_add_only_the_hit_edge_zone_to_the_spatial_drop_allowance()
    {
        // At X = 5 the 6e-12 scaled zero applies after adding the two zones.
        const double height = 5e-6;
        const double tolerance = 1e-6;
        var (body, face) = Top();
        var arc = Secant(height);
        var accepted = WithContactEdgeTolerance(body, height - tolerance - 5e-12);
        var rejected = WithContactEdgeTolerance(body, height - tolerance - 8e-12);
        await CheckShallowContact(Classify(accepted, face, arc, tolerance), accepted, height);
        await CheckCrossings(Classify(rejected.WithTolerance(1e-3), face, arc, tolerance), height);
    }

    [Test]
    public async Task Should_keep_distinct_crossings_just_beyond_the_system_contact_zone()
    {
        const double height = Brep.DefaultTolerance + 1e-9;
        var (body, face) = Top();
        var zoned = WithContactEdgeTolerance(body, Brep.DefaultTolerance);
        await CheckCrossings(Classify(zoned, face, Secant(height)), height);
    }

    [Test]
    public async Task Should_keep_both_trim_roots_for_a_tilted_circle_inside_the_plane_distance_band()
    {
        // Translating along X makes the plane band wider than the control net's Z displacement.
        // The line's angle to the circle plane still disallows a touch (#14599).
        const double offset = 100000;
        const double height = 5e-6;
        var plane = new PlanarSurface3d(new(offset, 0, 0), new(1, 0, 0), new(0, 1, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 10, 10));
        var arc = Secant(height);
        var (sin, cos) = Math.SinCos(2e-6);
        var controls = arc.ControlPoints.ToArray().Select(p =>
            new Point3d(offset + 5 + (p.X - 5) * cos, p.Y, (p.X - 5) * sin)).ToArray();
        var tilted = new BSplineCurve(2, controls, arc.Knots, arc.Weights);
        await Assert.That(controls.Max(p => Math.Abs(p.Z))).IsLessThan(1e-7);
        await Assert.That(tilted.TryGetAnalyticGeometry(out var geometry)).IsTrue();
        await Assert.That(Math.Abs(((CircularArc3d)geometry!).Circle.Frame.ZAxis.X)).IsGreaterThan(1e-6);
        await CheckCrossings(Classify(body, new(0), tilted), height);
    }

    [Test]
    [Arguments(2e-5)]
    [Arguments(3.5e-5)]
    public async Task Should_preserve_both_deeper_crossings_inside_the_projection_tolerance(double height)
    {
        var (body, face) = Top();
        var edge = body.ClosestEdgeTo(new(5, 0, 1))!.Value.Edge!.Value;
        // The managed primitive has exact edges. A wider body tolerance alone adds
        // nothing to an edge's zone. The middle needs subdivision to prove the run.
        foreach (var model in new[] { body, body.WithTolerance(1e-3) })
        {
            var result = Classify(model, face, Secant(height));
            await CheckCrossings(result, height);
            await CheckEdgeRun(result.Intervals[1], edge);
            await Assert.That(result.Intervals[1].Midpoint.SurfaceParameters.Y).IsEqualTo(-height).Within(1e-12);
            await Assert.That(result.Intervals[0].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
            await Assert.That(result.Intervals[2].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
            await Assert.That(result.IsolatedContacts.IsEmpty).IsTrue();
        }
    }

    [Test]
    [Arguments(2e-5)]
    [Arguments(3.5e-5)]
    public async Task Should_prove_the_two_free_ends_with_the_stored_primitive_edge_zone(double height)
    {
        // SolidCore topology/brep/p3.rs gives the box edges the system zone.
        // The two outer intervals need the combined 5e-5 band for a whole-piece bound.
        var (body, face) = Top();
        var zoned = WithContactEdgeTolerance(body, Brep.DefaultTolerance);
        var edge = zoned.ClosestEdgeTo(new(5, 0, 1))!.Value.Edge!.Value;
        var result = Classify(zoned, face, Secant(height));
        await CheckCrossings(result, height);
        for (var i = 0; i < result.Intervals.Length; i++)
            await CheckEdgeRun(result.Intervals[i], edge);
        await Assert.That(result.IsolatedContacts.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_refuse_the_run_when_the_middle_of_the_arc_exceeds_the_band()
    {
        const double height = 3.5e-5;
        var (body, face) = Top();
        var result = Classify(body, face, Secant(height), 3e-5);
        await CheckCrossings(result, height);
        await Assert.That(result.Intervals[1].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Outside);
    }

    [Test]
    public async Task Should_refuse_free_ends_over_half_a_degree_from_the_edge_even_in_a_wide_band()
    {
        const double height = 2e-5;
        var (body, face) = Top();
        var result = Classify(body, face, Arc(-.012, .012, height), .002);
        await CheckCrossings(result, height);
        await CheckEdgeRun(result.Intervals[1], body.ClosestEdgeTo(new(5, 0, 1))!.Value.Edge!.Value);
        await Assert.That(result.Intervals[0].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(result.Intervals[2].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
    }

    [Test]
    [Arguments(2e-7)]
    [Arguments(5e-7)]
    [Arguments(2e-5)]
    [Arguments(3.5e-5)]
    public async Task Should_keep_two_roots_for_the_same_lens_authored_in_uv(double height)
    {
        var (body, face) = Top();
        // The top face uses world X and Y directly. CurveOnSurface ignores the controls' Z.
        var trace = new CurveOnSurface(body.GetFace(face).Surface, Secant(height));
        foreach (var result in new[] { body.ClassifyFaceCurve(face, trace, 4e-5), Classify(body, face, trace) })
        {
            await CheckCrossings(result, height);
            await Assert.That(result.Intervals[1].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Outside);
        }
    }

    [Test]
    public async Task Should_drop_to_the_contact_in_the_original_asymmetric_clock_in_both_directions()
    {
        var (body, face) = Top();
        var arc = Arc(-.0025, .004, 1e-6);
        var forward = Classify(body, face, arc);
        var reverse = Classify(body, face, arc.Reverse());
        await Assert.That(forward.Intervals.Length).IsEqualTo(2);
        await Assert.That(reverse.Intervals.Length).IsEqualTo(2);
        var contact = forward.Intervals[0].End;
        await Assert.That(contact.Parameter).IsLessThan(.4);
        await Assert.That(arc.Evaluate(contact.Parameter).X).IsEqualTo(5d).Within(1e-9);
        await Assert.That(reverse.Intervals[0].End.Parameter).IsEqualTo(1 - contact.Parameter).Within(1e-8);
        await Assert.That(reverse.Intervals[0].End.Classification.Edge).IsEqualTo(contact.Classification.Edge);
    }

    [Test]
    public async Task Should_require_a_coplanar_circle_and_an_accepted_gap_before_combining_roots()
    {
        const double height = 5e-6;
        var (body, face) = Top();
        var arc = Secant(height);
        await CheckCrossings(Classify(body, face, arc, 1e-6), height);
        var raised = new BSplineCurve(2, arc.ControlPoints.ToArray().Select(p => p.Along(new(0, 0, 1), 1e-6)).ToArray(),
            arc.Knots, arc.Weights);
        await CheckCrossings(Classify(body, face, raised), height);
        var conic = new BSplineCurve(2, arc.ControlPoints, arc.Knots, [1d, .95, 1d]);
        await Assert.That(Classify(body, face, conic).Intervals.Length).IsEqualTo(3);

        await Assert.That(body.TryClassifyFaceCurve(face, arc, new(.5, 1), out var partial, 4e-5)).IsTrue();
        await Assert.That(partial!.Intervals.Length).IsEqualTo(2);
        await Assert.That(partial.Intervals[0].Start.Parameter).IsEqualTo(.5);
        await Assert.That(partial.Intervals[0].Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(partial.Intervals[0].End.Parameter).IsGreaterThan(.5);
    }

    [Test]
    public async Task Should_keep_the_single_crossing_on_a_finite_edge_when_the_other_root_misses_it()
    {
        const double height = 5e-6;
        var (body, face) = Top();
        var arc = Secant(height);
        var shifted = new BSplineCurve(2, arc.ControlPoints.ToArray().Select(p => p.Along(new(-1, 0, 0), 5)).ToArray(),
            arc.Knots, arc.Weights);
        var result = Classify(body, face, shifted);
        var edge = body.ClosestEdgeTo(new(5, 0, 1))!.Value.Edge;
        var crossing = result.Intervals.ToArray().Single(part => part.End.Classification.Edge == edge).End;
        await Assert.That(crossing.SurfaceParameters.X).IsEqualTo(Math.Sqrt(height * (20 - height))).Within(1e-8);
    }

    private static async Task CheckEdgeRun(BrepFaceCurveInterval interval, BrepEdgeId edge)
    {
        foreach (var station in new[] { interval.Start, interval.Midpoint, interval.End })
        {
            await Assert.That(station.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
            await Assert.That(station.Classification.Edge).IsEqualTo(edge);
        }
    }

    private static async Task CheckCrossings(BrepFaceCurveClassification result, double height)
    {
        await Assert.That(result.Intervals.Length).IsEqualTo(3);
        var middle = result.Intervals[1];
        var halfChord = Math.Sqrt((20 - height) * height);
        await Assert.That(middle.Start.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
        await Assert.That(middle.End.Classification.Edge).IsEqualTo(middle.Start.Classification.Edge);
        await Assert.That(middle.Start.SurfaceParameters.X).IsEqualTo(5 - halfChord).Within(1e-8);
        await Assert.That(middle.End.SurfaceParameters.X).IsEqualTo(5 + halfChord).Within(1e-8);
    }

    private static BrepFaceCurveClassification Classify(Brep body, BrepFaceId face, ICurve3d curve, double tolerance = 4e-5) =>
        body.TryClassifyFaceCurve(face, curve, new(0, 1), out var result, tolerance) ? result :
            throw new InvalidOperationException("The planar trace was refused.");

    private static Brep WithContactEdgeTolerance(Brep body, double tolerance)
    {
        var edge = body.ClosestEdgeTo(new(5, 0, 1))!.Value.Edge!.Value;
        var record = BrepConverter.ToRecord(body);
        return BrepConverter.ToKernel(record with
        {
            Edges = [.. record.Edges.Select((e, i) => e with { Tolerance = i == edge.Index ? tolerance : Brep.DefaultTolerance })],
            Vertices = [.. record.Vertices.Select(v => v with { Tolerance = Brep.DefaultTolerance })],
        });
    }

    private static BSplineCurve Secant(double height)
    {
        var angle = Math.Acos(1 - (height + 4e-5) / 10);
        return Arc(-angle, angle, height);
    }

    private static (Brep Body, BrepFaceId Face) Top()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 1);
        var face = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).Plane is { } plane && plane.Origin.Z == 1 &&
                plane.AxisU.Z == 0 && plane.AxisV.Z == 0);
        return (body, face);
    }

    private static BSplineCurve Arc(double start, double end, double height)
    {
        const double radius = 10;
        var weight = Math.Cos((end - start) / 2);
        return BSplineCurve.FromControlNet(2,
            [Point(start, radius), Point((start + end) / 2, radius / weight), Point(end, radius)],
            [0d, 0d, 0d, 1d, 1d, 1d], [1d, weight, 1d]);

        Point3d Point(double angle, double r) =>
            new(5 + r * Math.Sin(angle), 10 - height - r * Math.Cos(angle), 1);
    }

    [Test]
    [Arguments(-.001, .002)]
    [Arguments(.002, -.001)]
    public async Task Should_use_one_trim_station_for_a_tangent_to_the_chart_boundary(double start, double end)
    {
        var (body, face) = Top();
        var arc = Arc(start, end, 0);

        await Assert.That(body.TryClassifyFaceCurve(face, arc, new(0, 1), out var result, 4e-5)).IsTrue();
        await Assert.That(result!.Intervals.Length).IsEqualTo(2);
        var edge = body.ClosestEdgeTo(new(5, 0, 1))!.Value.Edge!.Value;
        await CheckEdgeRun(result.Intervals[0], edge);
        await CheckEdgeRun(result.Intervals[1], edge);
        await Assert.That(arc.Evaluate(result.Intervals[0].End.Parameter).X).IsEqualTo(5).Within(1e-6);
        await Assert.That(result.IsolatedContacts.IsEmpty).IsTrue();
    }

    /// <summary>Checks that a projected spatial line keeps its own chart, including portions outside the support.</summary>
    [Test]
    public async Task Should_project_an_affine_face_trace_without_renormalizing_it()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(2, 0, 6, 2));
        var line = new Line3d(new(0, 1, 0), new(1, 0, 0));

        var success = body.TryClassifyFaceCurve(new(0), line, new(0, 8), out var result);

        await Assert.That(success).IsTrue();
        await Assert.That(result!.Intervals.Length).IsEqualTo(3);
        var interior = result.Intervals[1];
        await Assert.That(interior.Parameters.Min).IsEqualTo(2).Within(1e-12);
        await Assert.That(interior.Parameters.Max).IsEqualTo(6).Within(1e-12);
        await Assert.That(interior.Start.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
        await Assert.That(interior.End.Classification.Location).IsEqualTo(BrepFacePointLocation.Edge);
        await Assert.That(interior.Midpoint.SurfaceParameters).IsEqualTo(new Point2d(4, 1));
        await Assert.That(interior.Midpoint.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
    }

    /// <summary>Requires evidence over the entire spatial interval when the endpoints and midpoint are coplanar.</summary>
    [Test]
    public async Task Should_refuse_a_projection_that_hides_out_of_plane_parts()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var curve = new BSplineCurve(3, [new(.1, .5, 0), new(.3, .5, .1), new(.7, .5, -.1), new(.9, .5, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);

        var success = body.TryClassifyFaceCurve(new(0), curve, new(0, 1), out var result);

        await Assert.That(success).IsFalse();
        await Assert.That(result).IsNull();
    }
}

internal sealed class IsCurveOnFaceTests
{
    [Test]
    [Arguments("top", 2, 3, 30, 8, 15, 30, 1e-6, 1)]
    [Arguments("side", 0, 5, 10, 0, 15, 20, 1e-6, 1)]
    [Arguments("inside", 2, 3, 29, 8, 15, 29, 1e-6, 0)]
    [Arguments("above", 2, 3, 31, 8, 15, 31, 1e-6, 0)]
    [Arguments("past-trim", -5, 3, 30, 8, 15, 30, 1e-6, 0)]
    [Arguments("tilted", 2, 3, 29, 8, 15, 30, 1e-6, 0)]
    [Arguments("near-steep", 5, 5, 30, 5.005, 5, 29.9995, 1e-3, 0)]
    [Arguments("shared-edge", 2, 0, 30, 8, 0, 30, 1e-6, 2)]
    public async Task Should_match_native_box_face_membership(string fixture, double x, double y, double z, double u,
        double v, double w, double tolerance, int expected)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var segment = new LineSegment3d(new(x, y, z), new(u, v, w));
        var interval = new ParameterInterval(0, 1);
        var native = (await CurvatureSampleReference.Read())[$"curve-lies-on-face-{fixture}"];

        var count = Enumerable.Range(0, body.Faces.Length)
            .Count(i => body.IsCurveOnFace(new(i), segment, interval, tolerance));

        await Assert.That(count).IsEqualTo((int)native[0]);
        await Assert.That(count).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_test_the_requested_subinterval_against_a_hole()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var face = new BrepFaceId(0);
        var support = body.GetFace(face).Surface;
        var input = new BSplineCurve(1, [new(.2, .5, 0), new(.8, .5, 0)], [2, 2, 8, 8]);
        var trace = new CurveOnSurface(support, input);

        await Assert.That(body.IsCurveOnFace(face, trace, new(2, 8))).IsFalse();
        await Assert.That(body.IsCurveOnFace(face, trace, new(2, 3))).IsTrue();
        await Assert.That(body.IsCurveOnFace(face, trace, new(4.9, 5.1))).IsFalse();
        await Assert.That(() => body.IsCurveOnFace(face, trace, new(2, 8), tolerance: 0)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("interior", .16, .18, .65, .31, 1d, true)]
    [Arguments("crossing", .2, .5, .8, .5, 1d, false)]
    [Arguments("subinterval", .2, .5, .8, .5, .25, true)]
    [Arguments("hole", .45, .48, .55, .55, 1d, false)]
    [Arguments("hole-edge", .42, .4, .58, .4, 1d, true)]
    [Arguments("past-trim", .04, .2, .33, .27, 1d, false)]
    public async Task Should_match_native_membership_for_spatial_curves_on_a_trimmed_spline(string fixture, double x0, double y0,
        double x1, double y1, double end, bool expected)
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var spatial = BowlCurve(x0, y0, x1, y1);
        var native = (await CurvatureSampleReference.Read())[$"curve-lies-on-face-curved-{fixture}"];

        var actual = body.IsCurveOnFace(new(0), spatial, new(2, 2 + 4 * end), tolerance: 1e-6);

        await Assert.That(actual).IsEqualTo(native[0] != 0);
        await Assert.That(actual).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_reject_a_curve_whose_interior_departs_from_its_support()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var exact = BowlCurve(.16, .18, .65, .31);
        var controls = exact.ControlPoints.ToArray();
        controls[1] = controls[1].Along(new(0, 0, 1), .001);
        var departing = new BSplineCurve(exact.Degree, controls, exact.Knots);

        await Assert.That(body.IsCurveOnFace(new(0), departing, new(2, 6), tolerance: 1e-6)).IsFalse();
    }

    [Test]
    [Arguments("crossing", 1d)]
    [Arguments("subinterval", .25)]
    public async Task Should_classify_a_spatial_curve_in_its_original_parameter_interval(string fixture, double end)
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var spatial = BowlCurve(.2, .5, .8, .5);
        var reference = (await ClassifyFaceCurveTests.ReadNativeClasses())[$"face-spatial-curve-intervals-curved-{fixture}"];

        var found = body.TryClassifyFaceCurve(new(0), spatial, new(2, 2 + 4 * end), out var result, tolerance: 1e-6);

        await Assert.That(found).IsTrue();
        var intervals = result!.Intervals.ToArray();
        await Assert.That(intervals.Length).IsEqualTo(reference.Length / 3);
        for (var i = 0; i < intervals.Length; i++)
        {
            var expectedStart = 2 + 4 * reference[3 * i];
            var expectedEnd = 2 + 4 * reference[3 * i + 1];
            await Assert.That(intervals[i].Parameters.Min).IsEqualTo(expectedStart).Within(1e-6);
            await Assert.That(intervals[i].Parameters.Max).IsEqualTo(expectedEnd).Within(1e-6);
            await ClassifyFaceCurveTests.AssertStation(body, new(0), intervals[i].Midpoint, reference[3 * i + 2]);
        }
    }

    [Test]
    public async Task Should_recover_a_trace_in_a_rational_surface_chart()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl(remapChart: true, projectiveChart: true);
        var spatial = BowlCurve(.16, .18, .65, .31);
        var expected = (await CurvatureSampleReference.Read())["curve-lies-on-face-curved-rational-chart"][0] != 0;

        var actual = body.IsCurveOnFace(new(0), spatial, new(2, 6), tolerance: 1e-6);

        await Assert.That(actual).IsEqualTo(expected);
        await Assert.That(actual).IsTrue();
    }

    internal static BSplineCurve BowlCurve(double x0, double y0, double x1, double y1) =>
        new(2, [new(x0, y0, x0 * x0 + y0 * y0), new((x0 + x1) / 2, (y0 + y1) / 2, x0 * x1 + y0 * y1),
            new(x1, y1, x1 * x1 + y1 * y1)], [2, 2, 2, 6, 6, 6]);
}
