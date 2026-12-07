namespace TedToolkit.Geometry.Tests;

internal sealed class MeasureTests
{
    /// <summary>Checks normal angle, projected feet, and sectional curvature jumps for aligned and opposed supports.</summary>
    [Test]
    [Arguments("graph", false, false, .4)]
    [Arguments("opposed", false, true, .4)]
    [Arguments("same-graph-opposed", true, true, .4)]
    [Arguments("gap-angle", false, false, .3)]
    public async Task Should_match_the_pinned_station(string name, bool graphFirst, bool reversed, double parameter)
    {
        var first = graphFirst ? SeamContinuityReference.GraphFace() : SeamContinuityReference.PlaneFace();
        var second = name == "gap-angle" ? SeamContinuityReference.PlaneFace(tilted: true) : SeamContinuityReference.GraphFace();
        var measure = SeamContinuityQueries.Measure(SeamContinuityReference.Line, parameter, (first, false), (second, reversed));
        await SeamContinuityReference.CheckMeasure(name, measure);
    }

    /// <summary>Checks that a station parallel to either face normal is omitted.</summary>
    [Test]
    public async Task Should_omit_a_curve_running_along_the_normal()
    {
        var line = new LineSegment3d(new(0, .5, -.25), new(0, .5, .75));
        var measure = SeamContinuityQueries.Measure(line, .25, (SeamContinuityReference.PlaneFace(), false),
            (SeamContinuityReference.GraphFace(), false));
        await SeamContinuityReference.CheckMeasure("parallel-normal", measure);
    }

    /// <summary>Checks the native across-curve measurement between faces belonging to different snapshots.</summary>
    [Test]
    public async Task Should_measure_faces_from_separate_bodies()
    {
        var plane = new Brep([], [], [], [SeamContinuityReference.PlaneFace()], [], []);
        var graph = new Brep([], [], [], [SeamContinuityReference.GraphFace()], [], []);
        var measure = SeamContinuityQueries.Measure(SeamContinuityReference.Line, .4,
            (plane.GetFace(new(0)), false), (graph.GetFace(new(0)), false));
        await SeamContinuityReference.CheckMeasure("between-bodies", measure);
    }
}
