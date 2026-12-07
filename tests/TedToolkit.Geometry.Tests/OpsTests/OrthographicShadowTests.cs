using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicShadowTests
{
    private static readonly Frame3d Below = Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out var frame)
        ? frame : throw new InvalidOperationException("The shadow test frame is invalid.");

    [Test]
    [Arguments("screen-box")]
    [Arguments("in-front")]
    [Arguments("definite-priority")]
    public async Task Should_match_pinned_shadow_spans_for_bounded_straight_tracks(string name)
    {
        var expected = (await Native())[$"projected-shadow-{name}"];
        var height = name == "in-front" ? -2d : 2d;
        var wire = name == "definite-priority"
            ? new LineSegment3d(new(0, .5, 2), new(5, .5, 2))
            : new LineSegment3d(new(0, .95, height), new(5.2, .95, height));
        Brep[] bodies = name == "definite-priority"
            ? [Twisted(new(1, 0, 0), new(4, 0, .2), new(4, 1, 0), new(1, 1, .2)),
                BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(1, 0, 0)), 3, 1)]
            : [NarrowPatch()];
        var track = new OrthographicOcclusionTrackRecord(new(CurveConverter.ToRecord(wire), new(0, 1)));
        var result = OrthographicOcclusionOperations.Classify([track], bodies.Select(BrepConverter.ToRecord).ToArray(),
            FrameConverter.ToRecord(Below)).Single();
        if (name == "definite-priority")
        {
            await Assert.That(NativeAt(expected, .5)).IsEqualTo(OrthographicVisibility.Hidden);
            await Compare(result, [3, 0, .2, 0, .2, .8, 1, .8, 1, 0]);
        }
        else
        {
            await Compare(result, expected);
            if (name == "screen-box")
                await Assert.That(result[^1].Interval.Min).IsEqualTo(5.11 / 5.2).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_apply_the_shadow_range_to_tracks_in_the_whole_scene()
    {
        var strip = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(0, .95, 2)), 5.2, .01);
        var result = OrthographicScene.Project([NarrowPatch(), strip], [new(0), new(1)], Below);
        await Assert.That(result.UnsupportedFaces.Single()).IsEqualTo(new OrthographicUnsupportedFace(0, new(0)));
        var edge = result.Lines.Single(line => line.Placement == 1 &&
            line.Source is OrthographicSceneSource.Edge { Id.Index: 0 });
        var spans = edge.Pieces.Select(piece => new OrthographicOcclusionSpan(piece.Interval, piece.Visibility)).ToArray();
        await Compare(spans, (await Native())["projected-shadow-screen-box"]);
    }

    [Test]
    public async Task Should_find_the_depth_dip_even_though_the_screen_curve_is_straight()
    {
        var box = Twisted(new(0, 0, 1e-4), new(10, 0, -1e-4), new(10, 1, 1e-4), new(0, 1, -1e-4));
        var spline = new BSplineCurve(2,
            [new(0, .5, .0035625), new(5, .5, .0035625 - .3125), new(10, .5, 20 - .625 + .0035625)],
            [0, 0, 0, 1, 1, 1]);
        var input = new OrthographicOcclusionTrack(new(spline, new(0, 1)));
        var result = OrthographicOcclusion.Classify([input], [box], Frame3d.Identity).Single();
        var native = (await Native())["projected-shadow-depth-dip"];
        await Assert.That(NativeAt(native, .015)).IsEqualTo(OrthographicVisibility.Uncertain);
        var uncertain = result.Single(span => span.Visibility == OrthographicVisibility.Uncertain);
        var discriminant = Math.Sqrt(.625 * .625 - 80 * (.0035625 - .0001));
        await Assert.That(uncertain.Interval.Min).IsEqualTo((.625 - discriminant) / 40).Within(1e-9);
        await Assert.That(uncertain.Interval.Max).IsEqualTo((.625 + discriminant) / 40).Within(1e-9);
        await Assert.That(result.Count(span => span.Visibility == OrthographicVisibility.Visible)).IsEqualTo(2);
    }

    [Test]
    public async Task Should_split_an_edge_on_arc_at_both_entries_to_the_shadow_box()
    {
        var box = Twisted(new(99.997, -.02, 5), new(100.002, -.02, 5.0004),
            new(100.002, .02, 5), new(99.997, .02, 5.0004));
        await Assert.That(Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var plane)).IsTrue();
        var arc = new CircularArc3d(new(plane, 100), -.011, .3817);
        var result = OrthographicOcclusion.Classify([new(new(arc, new(-.011, .3817)))], [box], Frame3d.Identity).Single();
        var native = (await Native())["projected-shadow-folded-arc"];
        await Compare(result, native);
        var uncertain = result.Single(span => span.Visibility == OrthographicVisibility.Uncertain);
        var angle = Math.Acos(99.997 / 100);
        await Assert.That(uncertain.Interval.Min).IsEqualTo(-angle).Within(2e-9);
        await Assert.That(uncertain.Interval.Max).IsEqualTo(angle).Within(2e-9);
    }

    private static Brep NarrowPatch() =>
        Twisted(new(5.11, 0, 0), new(5.12, 0, .02), new(5.32, 1, 0), new(5.31, 1, .02));

    private static Brep Twisted(Point3d bottomLeft, Point3d bottomRight, Point3d topRight, Point3d topLeft) =>
        BrepPrimitives.CreateRectangularSplineSheet(new(1, 1,
            [bottomLeft, topLeft, bottomRight, topRight], [0, 0, 1, 1], [0, 0, 1, 1]), null);

    private static async Task Compare(IReadOnlyList<OrthographicOcclusionSpan> result, double[] expected)
    {
        await Assert.That(result.Count).IsEqualTo((int)expected[0])
            .Because(string.Join(", ", result.Select(span => $"{span.Interval.Min:G5}–{span.Interval.Max:G5} {span.Visibility}")));
        var i = 1;
        foreach (var span in result)
        {
            // The native face boxes include padding for their sampled trims.
            await Assert.That(span.Interval.Min).IsEqualTo(expected[i++]).Within(1e-6);
            await Assert.That(span.Interval.Max).IsEqualTo(expected[i++]).Within(1e-6);
            await Assert.That(span.Visibility).IsEqualTo((OrthographicVisibility)expected[i++]);
        }
    }

    private static OrthographicVisibility NativeAt(double[] row, double t) =>
        (OrthographicVisibility)row.Skip(1).Chunk(3).Single(piece => piece[0] <= t && t < piece[1])[2];

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
