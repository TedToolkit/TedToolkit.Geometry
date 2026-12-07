namespace TedToolkit.Geometry.Tests;

internal sealed class FindOverlapTests
{
    private static readonly ParameterInterval Unit = new(0, 1);

    /// <summary>Matches the fraction and direction of a partial line run and distinguishes a point contact.</summary>
    [Test]
    [Arguments("partial", 5d, 15d, 0d)]
    [Arguments("reversed", 15d, 5d, 0d)]
    [Arguments("offset", 5d, 15d, .001)]
    [Arguments("apart", 0d, 10d, .5)]
    [Arguments("point", 10d, 20d, 0d)]
    public async Task Should_match_pinned_lines(string name, double start, double end, double y)
    {
        var first = new LineSegment3d(default, new(10, 0, 0));
        var second = new LineSegment3d(new(start, y, 0), new(end, y, 0));
        await Compare(name, CurveProximity.FindOverlap(first, Unit, second, Unit, .01));
    }

    /// <summary>Certifies connected splines and refuses to span a positional break.</summary>
    [Test]
    [Arguments("broken", .1, .9, 1d, 1d)]
    [Arguments("joined", .5, .5, 1d, 1d)]
    [Arguments("before-break", .1, .9, .05, .25)]
    public async Task Should_check_full_multiplicity_knots(string name, double left, double right, double lineEnd, double splineEnd)
    {
        var first = new LineSegment3d(default, new(1, 0, 0));
        var spline = new HomogeneousBSplineCurve(1,
            [new(default, 1), new(new(left, 0, 0), 1), new(new(right, 0, 0), 1), new(new(1, 0, 0), 1)], [0, 0, .5, .5, 1, 1]);
        var result = CurveProximity.FindOverlap(first, new(0, lineEnd), spline, new(0, splineEnd), .01);
        await Compare(name, result);
    }

    /// <summary>Uses the actual geometric distance across unequal charts, including on opposite sides of the sagitta.</summary>
    [Test]
    [Arguments("below-sagitta", .5)]
    [Arguments("above-sagitta", 1.01)]
    public async Task Should_measure_the_arc_to_chord_clearance(string name, double factor)
    {
        var circle = new Circle3d(Frame3d.Identity, 4);
        var half = Math.Asin(.1 / 4);
        var height = 4 * Math.Cos(half);
        var chord = new LineSegment3d(new(-.1, height, 0), new(.1, height, 0));
        await Compare(name, CurveProximity.FindOverlap(chord, Unit, circle, new(Math.PI / 2 - half, Math.PI / 2 + half),
            factor * (4 - height)));
    }

    /// <summary>Certifies closed loops when the seams coincide or differ, and detects opposite traversal.</summary>
    [Test]
    [Arguments("closed", false, false)]
    [Arguments("shifted-seam", true, false)]
    [Arguments("reversed-loop", false, true)]
    public async Task Should_match_closed_runs(string name, bool shifted, bool reversed)
    {
        var x = shifted ? new Vector3d(0, 1, 0) : new(1, 0, 0);
        var y = shifted ? new Vector3d(-1, 0, 0) : new(0, reversed ? -1 : 1, 0);
        if (!Frame3d.TryCreate(default, x, y, out var frame))
            throw new InvalidOperationException("The circle frame is invalid.");
        var whole = new ParameterInterval(0, Math.Tau);
        await Compare(name, CurveProximity.FindOverlap(new Circle3d(Frame3d.Identity, 4), whole, new Circle3d(frame, 4), whole, .001));
    }

    /// <summary>Rejects invalid dimensions and observes cancellation before doing geometric work.</summary>
    [Test]
    public async Task Should_validate_intervals_distance_and_cancellation()
    {
        var line = new LineSegment3d(default, new(1, 0, 0));
        Action noInterval = () => CurveProximity.FindOverlap(line, default, line, Unit, .01);
        Action noDistance = () => CurveProximity.FindOverlap(line, Unit, line, Unit, 0);
        Action cancelled = () => CurveProximity.FindOverlap(line, Unit, line, Unit, .01, new CancellationToken(true));
        await Assert.That(noInterval).Throws<ArgumentOutOfRangeException>();
        await Assert.That(noDistance).Throws<ArgumentOutOfRangeException>();
        await Assert.That(cancelled).Throws<OperationCanceledException>();
    }

    private static async Task Compare(string name, CurveOverlapResult actual)
    {
        var expected = (await CurvatureSampleReference.Read())[$"overlap-{name}"];
        await Assert.That((int)actual.Status).IsEqualTo((int)expected[0]);
        await Assert.That(actual.Run.HasValue).IsEqualTo(expected.Length > 1);
        if (actual.Run is not { } run)
            return;
        await Assert.That(run.SameDirection).IsEqualTo(expected[1] == 1);
        await Assert.That(run.FirstFractions.Min).IsEqualTo(expected[2]).Within(1e-10);
        await Assert.That(run.FirstFractions.Max).IsEqualTo(expected[3]).Within(1e-10);
        await Assert.That(run.SecondFractions.Min).IsEqualTo(expected[4]).Within(1e-10);
        await Assert.That(run.SecondFractions.Max).IsEqualTo(expected[5]).Within(1e-10);
    }
}
