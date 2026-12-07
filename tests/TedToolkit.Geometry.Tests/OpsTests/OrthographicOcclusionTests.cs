using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicOcclusionTests
{
    private static readonly Frame3d View = Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out var frame)
        ? frame : throw new InvalidOperationException("The test view is invalid.");

    [Test]
    [Arguments("rectangle")]
    [Arguments("window")]
    [Arguments("boundary")]
    [Arguments("near-depth")]
    [Arguments("hidden-beats-boundary")]
    [Arguments("sphere")]
    public async Task Should_match_the_pinned_visibility_and_original_parameter_intervals(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var expected = reference[$"projected-visibility-{name}"];
        var rect = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        (LineSegment3d Line, Brep[] Bodies) test = name switch
        {
            "window" => (new(new(-1, 1, 2), new(5, 1, 2)), [WithWindow()]),
            "boundary" => (new(new(-1, 0, 2), new(3, 0, 2)), [rect]),
            "near-depth" => (new(new(-1, .5, 1e-7), new(3, .5, 1e-7)), [rect]),
            "hidden-beats-boundary" => (new(new(-1, .5, 2), new(3, .5, 2)),
                [BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(0, .5, 0)), 2, 1), rect]),
            "sphere" => (new(new(-4, .5, 5), new(4, .5, 5)), [BrepPrimitives.CreateSphere(Frame3d.Identity, 2)]),
            _ => (new(new(-1, .5, 2), new(3, .5, 2)), [rect]),
        };
        var record = new OrthographicOcclusionTrackRecord(new(CurveConverter.ToRecord(test.Line), new(0, 1)));
        var result = OrthographicOcclusionOperations.Classify([record], test.Bodies.Select(BrepConverter.ToRecord).ToArray(),
            FrameConverter.ToRecord(View)).Single();
        await Assert.That(result.Length).IsEqualTo((int)expected[0])
            .Because($"{name} produced {string.Join(", ", result.Select(piece => piece.ToString()))}");
        var i = 1;
        foreach (var span in result)
        {
            await Assert.That(span.Interval.Min).IsEqualTo(expected[i++]).Within(1e-7);
            await Assert.That(span.Interval.Max).IsEqualTo(expected[i++]).Within(1e-7);
            await Assert.That(span.Visibility).IsEqualTo((OrthographicVisibility)expected[i++]);
        }
    }

    [Test]
    public async Task Should_apply_the_own_face_margin_and_ignore_exact_ray_start_contacts()
    {
        var rectangle = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        ProjectedCurveTrack near = new(new LineSegment3d(new(.25, .5, 1e-7), new(1.75, .5, 1e-7)), new(0, 1));
        ProjectedCurveTrack on = new(new LineSegment3d(new(.25, .5, 0), new(1.75, .5, 0)), new(0, 1));
        OrthographicOcclusionTrack[] tracks = [new(near, 0, [new(0)]), new(near), new(on)];
        var result = OrthographicOcclusion.Classify(tracks, [rectangle], View);
        await Assert.That(result[0].Single().Visibility).IsEqualTo(OrthographicVisibility.Visible);
        await Assert.That(result[1].Single().Visibility).IsEqualTo(OrthographicVisibility.Uncertain);
        await Assert.That(result[2].Single().Visibility).IsEqualTo(OrthographicVisibility.Visible);
    }

    [Test]
    public async Task Should_allow_freeform_faces_to_hide_tracks_when_enabled()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl(withHole: false);
        OrthographicOcclusionTrack track = new(new(new LineSegment3d(new(.2, .5, 3), new(.8, .5, 3)), new(0, 1)));
        var omitted = OrthographicOcclusion.Classify([track], [body], View);
        var included = OrthographicOcclusion.Classify([track], [body], View, includeFreeform: true);
        await Assert.That(omitted.Single().Single().Visibility).IsEqualTo(OrthographicVisibility.Uncertain);
        await Assert.That(included.Single().Single().Visibility).IsEqualTo(OrthographicVisibility.Hidden);
        await Assert.That(() => OrthographicOcclusion.Classify([track], [body], View, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_bisect_a_depth_transition_away_from_projected_face_boundaries()
    {
        var rectangle = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        OrthographicOcclusionTrack track = new(new(new LineSegment3d(new(.25, .5, -1), new(1.75, .5, 1)), new(0, 1)));
        var result = OrthographicOcclusion.Classify([track], [rectangle], View).Single();
        await Assert.That(result.Length).IsEqualTo(2);
        await Assert.That(result[0].Visibility).IsEqualTo(OrthographicVisibility.Visible);
        await Assert.That(result[1].Visibility).IsEqualTo(OrthographicVisibility.Hidden);
        await Assert.That(result[0].Interval.Max).IsEqualTo(.5).Within(1e-8);
        await Assert.That(result[0].Interval.Max).IsEqualTo(result[1].Interval.Min);
    }

    private static Brep WithWindow()
    {
        var outer = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 2);
        Point3d[] corners = [new(1, .5, 0), new(1, 1.5, 0), new(3, 1.5, 0), new(3, .5, 0)];
        var edges = new BrepEdge[4];
        var uses = new BrepEdgeUse[4];
        for (var i = 0; i < corners.Length; i++)
        {
            var next = (i + 1) % corners.Length;
            var boundary = new LineSegment3d(corners[i], corners[next]);
            var pcurve = new LineSegment3d(ToUv(corners[i]), ToUv(corners[next]));
            edges[i] = new(boundary, new(0, 1), new BrepVertexId(i + 4), new BrepVertexId(next + 4));
            uses[i] = new(new(i + 4), false, pcurve);
        }
        return new([.. outer.Vertices, .. corners.Select(p => new BrepVertex(p))], [.. outer.Edges, .. edges],
            [outer.Loops[0], new(uses)], [outer.Faces[0].WithLoops([new(0), new(1)])], outer.Shells.ToArray(), outer.Regions.ToArray());

        static Point3d ToUv(Point3d point) => new(point.X / 4, point.Y / 2, 0);
    }
}
