using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarPolylineRunTests
{
    [Test]
    [Arguments("polyline-open", false)]
    [Arguments("polyline-smooth-loop", true)]
    [Arguments("polyline-open-ring", false)]
    [Arguments("polyline-square", true)]
    [Arguments("polyline-single-corner", true)]
    [Arguments("polyline-step", false)]
    [Arguments("polyline-angle-boundary", false)]
    [Arguments("polyline-collapse", true)]
    [Arguments("polyline-empty", true)]
    public async Task Should_match_native_turn_runs_and_share_break_points(string key, bool closed)
    {
        var native = await MeshEditGeometryTests.ReadNative();
        var angle = Math.PI / 18;
        Coordinate2[] points = key switch
        {
            "polyline-open" => [default, new(10, 0), new(10, 10), new(10 + 10 * Math.Sin(angle), 10 + 10 * Math.Cos(angle))],
            "polyline-smooth-loop" or "polyline-open-ring" => Ring(),
            "polyline-square" => [default, new(10, 0), new(10, 10), new(0, 10)],
            "polyline-single-corner" => Drop(),
            "polyline-step" => [default, new(0, .0004), new(10, 0), new(10, 0), new(20, 0)],
            "polyline-angle-boundary" => [default, new(2, 0), new(2, 1)],
            "polyline-collapse" => [new(3, 4), new(3, 4)],
            _ => [],
        };
        var onBoundary = key == "polyline-angle-boundary";
        var runs = PlanarPolylineOperations.SplitAtTurns(points, closed, onBoundary ? 1 : .001, onBoundary ? 0 : .866);
        await SplineSpaceTests.Match([runs.Length, .. runs.SelectMany(run => new[] { Flag(run.Closed), run.Points.Length }
            .Concat(run.Points.SelectMany(p => new[] { p.X, p.Y })))], native[key], key);
        for (var i = 1; i < runs.Length; i++)
            await Assert.That(runs[i - 1].Points[^1]).IsEqualTo(runs[i].Points[0]);
        if (key == "polyline-smooth-loop")
        {
            await Assert.That(runs[0].Closed).IsTrue();
            await Assert.That(runs[0].Points.Length).IsEqualTo(points.Length - 1);
        }
        if (key is "polyline-square" or "polyline-single-corner")
        {
            await Assert.That(runs[0].Points[0]).IsEqualTo(runs[^1].Points[^1]);
            await Assert.That(runs.All(run => !run.Closed)).IsTrue();
        }
    }

    [Test]
    [Arguments("polyline-nan-open", false)]
    [Arguments("polyline-nan-loop", true)]
    public async Task Should_match_native_run_boundaries_when_a_point_has_no_direction(string key, bool closed)
    {
        var native = await MeshEditGeometryTests.ReadNative();
        var runs = PlanarPolylineOperations.SplitAtTurns([default, new(10, 0), new(double.NaN, 0), new(30, 0), new(40, 0)],
            closed, .001, .866);
        await SplineSpaceTests.Match([runs.Length, .. runs.SelectMany(run =>
            new[] { Flag(run.Closed), run.Points.Length, run.Points.Count(p => double.IsNaN(p.X)) })], native[key], key);
        await Assert.That(runs.Length).IsGreaterThan(1);
        await Assert.That(runs.All(run => !run.Closed)).IsTrue();
    }

    private static Coordinate2[] Ring()
    {
        var points = new Coordinate2[49];
        for (var i = 0; i < 48; i++)
        {
            var (sin, cos) = Math.SinCos(Math.Tau * i / 48);
            points[i] = new(50 + 5 * cos, 50 + 5 * sin);
        }
        points[^1] = points[0];
        return points;
    }

    private static Coordinate2[] Drop()
    {
        var points = new Coordinate2[42];
        for (var i = 0; i <= 40; i++)
        {
            var (sin, cos) = Math.SinCos((30 + 7.5 * i) * Math.PI / 180);
            points[i] = new(5 * cos, 5 * sin);
        }
        points[^1] = new(5 / Math.Cos(Math.PI / 6), 0);
        return points;
    }

    private static double Flag(bool value) => value ? 1 : 0;
}
