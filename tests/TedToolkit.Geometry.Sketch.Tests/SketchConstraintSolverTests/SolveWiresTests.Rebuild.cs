using System.Collections.Immutable;
using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed partial class SolveWiresTests
{
    /// <summary>Moves a coincidence class to its target and solves the attached wire without consuming design freedom.</summary>
    [Test]
    public async Task Should_keep_the_temporary_target_of_a_joined_spatial_point()
    {
        var native = Read("temporary-target-moves-a-joined-spatial-wire");
        Point3d[] points = [new(0, 0, 0), new(10, 0, 0), new(10, 0, 0), new(10, 0, 10), new(4, 6, 21)];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Segments = [new(0, 1), new(2, 3)],
            Constraints = [new(Kind.Coincident, 1, 2), Fix(0, points[0]), new(Kind.AlongAxis, 1) { Axis = WireAxis3d.Z }],
            PointTarget = new(2, new(20, 5, 0)),
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        await Assert.That(result.Points[1]).IsEqualTo(result.Points[2]);
        await Assert.That(points[2]).IsEqualTo(new Point3d(10, 0, 0));
    }

    /// <summary>Releases a conflicting temporary target and solves the driving length from the direction of that target.</summary>
    [Test]
    public async Task Should_retry_without_the_preference_when_a_length_prevents_the_target()
    {
        var native = Read("temporary-target-released-for-a-driving-length");
        Point3d[] points = [new(0, 0, 0), new(5, 0, 0)];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Segments = [new(0, 1)],
            Constraints = [Fix(0, points[0]), new(Kind.Distance, 0, 1) { Value = 5 }],
            PointTarget = new(1, new(0, 0, 8)),
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        await MatchDimensions(result, native);
        await Assert.That(result.Points[1].Z).IsEqualTo(5).Within(1e-7);
    }

    /// <summary>Rebuilds the clamped control spline over solved controls and matches its samples span by span.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_rebuild_the_control_spline_from_its_solved_controls(bool multiSpan)
    {
        var native = Read(multiSpan ? "rebuild-multi-span-control-wire" : "rebuild-control-wire-with-reduced-degree");
        Point3d[] points = [new(0, 0, 0), new(10, 20, 5), new(30, 25, -10), new(50, 0, 15)];
        if (multiSpan)
            points = [.. points, new(60, -5, 10), new(80, 1, 3)];
        var indices = Enumerable.Range(0, points.Length).ToImmutableArray();
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Splines = [new(indices, multiSpan ? 3 : 7)],
            Constraints = [OntoXy(2)],
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        var spline = result.Splines.Single();
        await Assert.That(spline.IsClamped).IsTrue();
        await Assert.That(spline.ControlPoints.ToArray().SequenceEqual(result.Points)).IsTrue();
        var breaks = spline.Knots.ToArray().Distinct().ToArray();
        for (var index = 0; index < breaks.Length; index++)
            await Assert.That(breaks[index]).IsEqualTo((double)index / (breaks.Length - 1)).Within(1e-12);
        await MatchSpline(spline, native.Splines.Single(), breaks);
    }

    /// <summary>Rebuilds the centripetal curve through moved fit points with the open and closed end policies.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_rebuild_a_centripetal_wire_through_its_solved_points(bool closed)
    {
        var native = Read(closed ? "rebuild-closed-fit-wire" : "rebuild-open-fit-wire");
        Point3d[] points = [new(0, 0, 0), new(10, 3, 5), new(13, 7, 2), new(6, 12, -3)];
        if (closed)
            points = [.. points, points[0]];
        var indices = Enumerable.Range(0, points.Length).ToImmutableArray();
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Splines = [new(indices)],
            Constraints = [OntoXy(1)],
        });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        var spline = result.Splines.Single();
        var breaks = spline.Knots.ToArray().Distinct().ToArray();
        var times = new double[result.Points.Length];
        for (var index = 1; index < times.Length; index++)
        {
            var from = result.Points[index - 1];
            var to = result.Points[index];
            var distance = double.Hypot(double.Hypot(to.X - from.X, to.Y - from.Y), to.Z - from.Z);
            times[index] = times[index - 1] + Math.Sqrt(distance);
        }

        await Assert.That(breaks.Length).IsEqualTo(times.Length);
        for (var index = 0; index < times.Length; index++)
        {
            await Assert.That(breaks[index]).IsEqualTo(times[index] / times[^1]).Within(1e-12);
            await MatchPoint(spline.Evaluate(breaks[index]), native.Points[index]);
        }

        await MatchSpline(spline, native.Splines.Single(), breaks);
    }

    /// <summary>Restores neighboring controls that collapsed while publishing a valid independent wire.</summary>
    [Test]
    public async Task Should_restore_the_original_spline_when_a_control_pair_collapses()
    {
        var native = Read("adjacent-controls-collapse-and-roll-back");
        Point3d[] points = [new(0, 0, 0), new(0, 0, 1), new(4, 1, 2), new(8, 0, 3), new(20, 0, 0), new(21, 1, 30)];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Segments = [new(4, 5)],
            Splines = [new([0, 1, 2, 3], 3)],
            Constraints = [Fix(0, points[0]), OntoXy(1), new(Kind.AlongAxis, 0) { Axis = WireAxis3d.Z }],
        });

        // The native report counts the point-on-plane row solved before the curve failed to rebuild.
        await MatchReport(result, native, expectedFreedom: native.Dof + 1);
        await MatchPoints(result, native);
        await MatchSpline(result.Splines.Single(), native.Splines.Single(), [0, 1]);
    }

    /// <summary>Rejects a fit whose sampled curve leaves the spatial coordinate range even though its fit points are in range.</summary>
    [Test]
    public async Task Should_restore_a_fit_spline_whose_rebuilt_samples_leave_the_spatial_range()
    {
        var native = Read("fit-wire-samples-exceed-spatial-range");
        const double Limit = 1e9;
        Point3d[] points =
        [
            new(Limit - 10, 0, 0), new(Limit - 2, 10, 0), new(Limit - 2, 20, 0), new(Limit - 10, 30, 0),
        ];
        var result = SketchConstraintSolver.SolveWires(new WireSolveRequest3d(points)
        {
            Splines = [new([0, 1, 2, 3])],
            Constraints = [Fix(1, new(Limit - 0.1, 10, 0)), Fix(2, new(Limit - 0.1, 20, 0))],
        });

        await MatchReport(result, native);
        await MatchPoints(result, native, 1e-6);
        var spline = result.Splines.Single();
        await MatchSpline(spline, native.Splines.Single(), spline.Knots.ToArray().Distinct().ToArray(), 1e-6);
    }

    private static WireConstraint3d OntoXy(int point) => new(Kind.OnPlane, point) { Plane = new(default, new(0, 0, 1)) };

    private static async Task MatchSpline(BSplineCurve spline, NativeSpline native, double[] breaks, double tolerance = 1e-7)
    {
        const int SamplesPerSpan = 24;
        await Assert.That(spline.Degree).IsEqualTo(native.Degree ?? 3);
        await Assert.That(native.Samples.Length).IsEqualTo(1 + SamplesPerSpan * (breaks.Length - 1));
        await MatchPoint(spline.Evaluate(breaks[0]), native.Samples[0], tolerance);
        for (var span = 0; span < breaks.Length - 1; span++)
        {
            for (var sample = 1; sample <= SamplesPerSpan; sample++)
            {
                var u = sample == SamplesPerSpan ? breaks[span + 1]
                    : breaks[span] + (breaks[span + 1] - breaks[span]) * sample / SamplesPerSpan;
                await MatchPoint(spline.Evaluate(u), native.Samples[span * SamplesPerSpan + sample], tolerance);
            }
        }
    }
}
