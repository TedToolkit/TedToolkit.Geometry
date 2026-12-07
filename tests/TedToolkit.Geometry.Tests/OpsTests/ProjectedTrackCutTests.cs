using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ProjectedTrackCutTests
{
    [Test]
    [Arguments("cross", 1)]
    [Arguments("overlap", 2)]
    [Arguments("near-chords", 2)]
    [Arguments("self", 1)]
    [Arguments("disjoint", 0)]
    public async Task Should_find_the_same_curve_events_as_pinned_hidden_lines(string name, int events)
    {
        var native = (await Native())[$"projected-track-{name}"];
        await Assert.That(native.Single()).IsEqualTo((double)events);
        var circle = new Circle3d(Frame3d.Identity, 1000);
        var start = circle.Evaluate(0);
        var end = circle.Evaluate(.2);
        var offset = new Vector3d(Math.Cos(.1), Math.Sin(.1), 3);
        var delta = Math.Acos(Math.Cos(.1) + .001);
        var fraction = Math.Sin(delta) / (2 * Math.Sin(.1));
        (ProjectedCurveTrack[] Tracks, double[][] Cuts) test = name switch
        {
            "cross" => ([Line(new(-2, 0, 0), new(2, 0, 0)), Line(new(0, -3, 5), new(0, 1, 5))], [[0, .5, 1], [0, .75, 1]]),
            "overlap" => ([Line(new(-2, 0, 0), new(2, 0, 0)), Line(new(3, 0, 5), new(-1, 0, 5))], [[0, .25, 1], [0, .25, 1]]),
            "near-chords" => ([new(circle, new(0, .2)), Line(start.Along(offset, 1), end.Along(offset, 1))],
                [[0, .1 - delta, .1 + delta, .2], [0, .5 - fraction, .5 + fraction, 1]]),
            "self" => ([new(new Polyline3d([new(-1, -1, 0), new(1, 1, 1), new(-1, 1, 2), new(1, -1, 3)]), new(0, 3))],
                [[0, .5, 2.5, 3]]),
            _ => ([Line(new(-2, 0, 0), new(2, 0, 0)), Line(new(0, 1, 1), new(0, 3, 1))], [[0, 1], [0, 1]]),
        };
        var records = test.Tracks.Select(track => new ProjectedCurveTrackRecord(CurveConverter.ToRecord(track.Curve), track.Interval))
            .ToArray();
        var actual = CurveOperations.FindProjectedTrackCuts(records, FrameConverter.ToRecord(Frame3d.Identity));
        await Assert.That(actual.Length).IsEqualTo(test.Cuts.Length);
        for (var i = 0; i < actual.Length; i++)
            await Compare(actual[i], test.Cuts[i]);
    }

    [Test]
    public async Task Should_cut_a_wire_at_the_pinned_rectangular_occluder_boundaries()
    {
        var native = (await Native())["projected-track-wire-around-rectangle"];
        await Assert.That(native[0]).IsEqualTo(3d);
        await Assert.That(native.Skip(1).Chunk(3).Select(piece => piece[2]).SequenceEqual([0d, 1d, 0d])).IsTrue();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 1, 1);
        var outline = box.GetOutlineStretches(new(0, 0, 1), 3);
        ProjectedCurveTrack[] tracks = [Line(new(-1, .5, 2), new(3, .5, 2)),
            .. outline.Select(stretch => new ProjectedCurveTrack(box.GetEdge(stretch.Edge).Curve, stretch.Interval))];
        var cuts = ProjectedCurveTracks.FindCuts(tracks, Frame3d.Identity);
        await Compare(cuts[0], [.. native.Skip(1).Chunk(3).Select(piece => piece[0]), native[^2]]);
    }

    [Test]
    public async Task Should_keep_tangent_contacts_and_the_original_parameters_of_a_reversed_elliptic_arc()
    {
        var circle = new Circle3d(Frame3d.Identity, 2);
        var tangency = ProjectedCurveTracks.FindCuts([new(circle, new(0, Math.Tau)),
            Line(new(-2, 2, 6), new(2, 2, 6))], Frame3d.Identity);
        await Compare(tangency[0], [0, Math.PI / 2, Math.Tau]);
        await Compare(tangency[1], [0, .5, 1]);

        var ellipse = new Ellipse3d(Frame3d.Identity, 4, 2);
        var arc = new EllipticalArc3d(ellipse, Math.PI / 4, -Math.PI);
        var reversed = ProjectedCurveTracks.FindCuts([new(arc, new(.25, .9)),
            Line(new(0, -3, 6), new(0, 3, 6))], Frame3d.Identity);
        await Compare(reversed[0], [.25, .75, .9]);
        await Compare(reversed[1], [0, 1d / 6, 1]);
    }

    [Test]
    public async Task Should_omit_collapsed_tracks_and_coincident_internal_stations()
    {
        var a = new Polyline3d([new(-2, 0, 0), new(0, 0, 0), new(2, 0, 0)]);
        var b = new Polyline3d([new(2, 0, 3), new(1, 0, 3), new(0, 0, 3), new(-2, 0, 3)]);
        ProjectedCurveTrack[] tracks = [new(a, new(0, 2)), new(b, new(0, 3)), Line(new(-1, 0, 4), new(-1, 0, 5))];
        var result = ProjectedCurveTracks.FindCuts(tracks, Frame3d.Identity);
        await Compare(result[0], [0, 2]);
        await Compare(result[1], [0, 3]);
        await Compare(result[2], [0, 1]);
        await Assert.That(() => ProjectedCurveTracks.FindCuts(tracks, Frame3d.Identity, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static ProjectedCurveTrack Line(Point3d start, Point3d end) => new(new LineSegment3d(start, end), new(0, 1));

    private static async Task Compare(IReadOnlyList<double> actual, double[] expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Length).Because(string.Join(", ", actual));
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-8);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
