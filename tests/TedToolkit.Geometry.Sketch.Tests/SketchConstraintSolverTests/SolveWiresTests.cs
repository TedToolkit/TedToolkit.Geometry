using System.Text.Json;
using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed partial class SolveWiresTests
{
    /// <summary>Counts three freedoms per unbound spatial point and leaves its initial position unchanged.</summary>
    [Test]
    public async Task Should_leave_unconstrained_spatial_geometry_where_it_starts()
    {
        Point3d[] points = [new(0, 0, 0), new(5, 6, 7), new(4, 3, 2)];
        var result = Solve(points, [new(0, 1)]);

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.FreedomCountComplete).IsTrue();
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(9);
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    /// <summary>Reduces the common spatial corner to a single point and aligns each wire along its own axis.</summary>
    [Test]
    public async Task Should_keep_a_fixed_corner_and_solve_joined_lines()
    {
        var native = Read("fixed-and-joined-corner");
        var result = Solve([new(0, 0, 0), new(50, 1, 1), new(50, 1, 1), new(49, 2, 40)], [new(0, 1), new(2, 3)],
            new(Kind.Coincident, 1, 2), Fix(0, new(0, 0, 0)), new(Kind.AlongAxis, 0) { Axis = WireAxis3d.X },
            new(Kind.AlongAxis, 1) { Axis = WireAxis3d.Z });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        await Assert.That(result.Points[1]).IsEqualTo(result.Points[2]);
    }

    /// <summary>Projects a spatial point to the nearest place on a fixed oblique line and leaves one freedom.</summary>
    [Test]
    public async Task Should_project_a_point_onto_a_line_far_from_the_origin()
    {
        var native = Read("far-point-on-an-oblique-line");
        var first = new Point3d(400000, -300000, 250000);
        var second = new Point3d(700000, 100000, 370000);
        var result = Solve([first, second, new(500000, -200000, 280000)], [new(0, 1)],
            Fix(0, first), Fix(1, second), new(Kind.PointOnLine, 2, 0));

        await MatchReport(result, native);
        await MatchPoints(result, native, 1e-6);
    }

    /// <summary>Drives spatial length and signed axis distances while measuring an independent reference distance.</summary>
    [Test]
    public async Task Should_measure_and_drive_distances_without_using_reference_values_as_constraints()
    {
        var native = Read("driving-lengths-and-reference-distance");
        var result = Solve([new(0, 0, 0), new(3, 4, 0), new(10, 0, 0), new(3, 5, 1)], [new(0, 1)],
            Fix(0, default), new(Kind.Distance, 0, 1) { Value = 10 }, Fix(2, new(10, 0, 0)),
            new(Kind.AxisDistance, 2, 3) { Axis = WireAxis3d.X, Reversed = true, Value = 20 },
            new(Kind.Distance, 2, 3) { Value = 1, IsDriven = true });

        await MatchReport(result, native);
        await MatchPoints(result, native);
        await MatchDimensions(result, native);
    }

    /// <summary>Uses fixed planes for a line direction, point projection and a distance on a chosen side.</summary>
    [Test]
    public async Task Should_solve_plane_membership_parallelism_and_signed_distance()
    {
        var native = Read("fixed-plane-relations");
        var result = Solve([new(0, 0, 0), new(10, 1, 7), new(3, 4, 5), new(1, -2, 3)], [new(0, 1)],
            Fix(0, default), new(Kind.ParallelToPlane, 0) { Plane = new(default, new(0, 0, 1)) },
            new(Kind.OnPlane, 2) { Plane = new(default, new(1, 0, 0)) },
            new(Kind.PlaneDistance, 3) { Plane = new(default, new(0, 1, 0)), Reversed = true, Value = 6 });

        await MatchReport(result, native);
        await MatchPoint(result.Points[0], native.Points[0]);
        await MatchPoint(result.Points[2], native.Points[2]);
        await MatchPoint(result.Points[3], native.Points[3]);
        await Assert.That(result.Points[1].Z).IsEqualTo(native.Points[1][2]).Within(1e-8);
        await MatchDimensions(result, native);
    }

    /// <summary>Leaves a singular parallel start and respects both the directed line and plane angle branches.</summary>
    [Test]
    public async Task Should_drive_angles_between_lines_and_to_a_plane()
    {
        var native = Read("directed-line-and-plane-angles");
        var result = Solve([new(0, 0, 0), new(10, 0, 0), new(0, 5, 0), new(10, 5, 0), new(0, 9, 0), new(0.1, 9, 10)],
            [new(0, 1), new(2, 3), new(4, 5)], Fix(0, default), Fix(1, new(10, 0, 0)), Fix(2, new(0, 5, 0)), Fix(4, new(0, 9, 0)),
            new(Kind.Angle, 0, 1) { Reversed = true, Value = Math.PI / 3 },
            new(Kind.PlaneAngle, 2) { Plane = new(default, new(0, 0, 1)), Reversed = true, Value = Math.PI / 2 });

        await MatchReport(result, native);
        await MatchDimensions(result, native);
        await Assert.That(result.Points[3].X).IsLessThan(0);
        await Assert.That(result.Points[5].X).IsEqualTo(0).Within(1e-8);
        await Assert.That(result.Points[5].Y).IsEqualTo(9).Within(1e-8);
        await Assert.That(result.Points[5].Z).IsLessThan(0);
    }

    /// <summary>Lines coincide in direction and position, with only a slide left when their lengths are equal.</summary>
    [Test]
    public async Task Should_solve_collinear_equal_length_lines()
    {
        var native = Read("collinear-equal-lengths");
        var result = Solve([new(0, 0, 0), new(10, 0, 0), new(0, 2, 1), new(6, 4, 2)], [new(0, 1), new(2, 3)],
            Fix(0, default), Fix(1, new(10, 0, 0)), new(Kind.Collinear, 0, 1), new(Kind.EqualLength, 0, 1));

        await MatchReport(result, native);
        await MatchPoints(result, native);
    }

    /// <summary>Preserves the opposite orientation of a parallel line and resolves a perpendicular relation from a singular start.</summary>
    [Test]
    public async Task Should_solve_parallel_and_perpendicular_spatial_lines()
    {
        var native = Read("parallel-and-square-spatial-lines");
        var result = Solve([new(0, 0, 0), new(10, 0, 0), new(0, 2, 1), new(-6, 4, 2), new(0, 5, 2), new(9, 5, 2)],
            [new(0, 1), new(2, 3), new(4, 5)], Fix(0, default), Fix(1, new(10, 0, 0)), Fix(4, new(0, 5, 2)),
            new(Kind.Parallel, 0, 1), new(Kind.Perpendicular, 0, 2));

        await MatchReport(result, native);
        await Assert.That(result.Points[3].Y - result.Points[2].Y).IsEqualTo(0).Within(1e-8);
        await Assert.That(result.Points[3].Z - result.Points[2].Z).IsEqualTo(0).Within(1e-8);
        await Assert.That(result.Points[3].X - result.Points[2].X).IsLessThan(0);
        await Assert.That(result.Points[5].X - result.Points[4].X).IsEqualTo(0).Within(1e-8);
    }

    /// <summary>Commits independent solutions while keeping the rejected component at its original fit points.</summary>
    [Test]
    public async Task Should_commit_successful_groups_after_a_different_group_conflicts()
    {
        var native = Read("independent-component-commits-after-conflict");
        var result = Solve([new(0, 0, 0), new(10, 0, 0), new(20, 0, 0), new(21, 1, 30)], [new(0, 1), new(2, 3)],
            Fix(0, default), Fix(1, new(0, 10, 0)), new(Kind.AlongAxis, 0) { Axis = WireAxis3d.X },
            new(Kind.AlongAxis, 1) { Axis = WireAxis3d.Z });

        await MatchReport(result, native);
        await MatchPoints(result, native);
    }

    /// <summary>Names the later incompatible fix on a coincident point and restores both input positions.</summary>
    [Test]
    public async Task Should_report_incompatible_fixes_in_a_coincidence_class()
    {
        var native = Read("conflicting-fixed-aliases");
        var result = Solve([new(0, 0, 0), new(1, 0, 0)], [],
            new(Kind.Coincident, 0, 1), Fix(0, new(2, 0, 0)), Fix(1, new(3, 0, 0)));

        await MatchReport(result, native);
        await MatchPoints(result, native);
    }

    /// <summary>Rolls back the anchors that would collapse a segment while retaining an independent solution.</summary>
    [Test]
    public async Task Should_reject_a_segment_that_cannot_be_rebuilt()
    {
        var native = Read("collapsed-segment-rolls-back");
        var result = Solve([new(0, 0, 0), new(10, 0, 0), new(50, 0, 0), new(51, 1, 30)], [new(0, 1), new(2, 3)],
            Fix(0, default), Fix(1, default), new(Kind.AlongAxis, 1) { Axis = WireAxis3d.Z });

        await MatchReport(result, native);
        await MatchPoints(result, native);
    }

    /// <summary>Reports an oversized component without naming any of its unsolved constraints as conflicts.</summary>
    [Test]
    public async Task Should_report_the_native_spatial_component_limit()
    {
        const int lineCount = 520;
        var native = Read("oversized-spatial-group");
        var points = Enumerable.Range(0, lineCount + 1).Select(index => new Point3d(index, index == 0 ? 0 : 0.1, 0)).ToArray();
        var segments = Enumerable.Range(0, lineCount).Select(index => new WireSegment3d(index, index + 1)).ToArray();
        var constraints = segments.Select((_, index) => new WireConstraint3d(Kind.AlongAxis, index) { Axis = WireAxis3d.X }).ToArray();
        var result = Solve(points, segments, constraints);

        await MatchReport(result, native);
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
        await Assert.That(result.ExceededWorkBudget).IsFalse();
    }

    private static WireConstraint3d Fix(int point, Point3d position) => new(Kind.Fix, point) { Position = position };

    private static WireSolveResult3d Solve(Point3d[] points, WireSegment3d[] segments, params WireConstraint3d[] constraints) =>
        SketchConstraintSolver.SolveWires(new(points) { Segments = segments, Constraints = constraints });

    private static async Task MatchReport(WireSolveResult3d result, NativeCase native, int? expectedFreedom = null)
    {
        await Assert.That(result.Succeeded).IsEqualTo(native.Ok);
        await Assert.That(result.FreedomCountComplete).IsEqualTo(native.Ok);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(expectedFreedom ?? native.Dof);
        await Assert.That(result.FailingConstraints.SequenceEqual(native.Failing)).IsTrue();
        await Assert.That(result.OversizedCoordinates).IsEqualTo(native.Oversized);
        await Assert.That(result.OversizedRows).IsEqualTo(native.OversizedRows);
    }

    private static async Task MatchPoints(WireSolveResult3d result, NativeCase native, double tolerance = 1e-7)
    {
        await Assert.That(result.Points.Length).IsEqualTo(native.Points.Length);
        for (var index = 0; index < native.Points.Length; index++)
            await MatchPoint(result.Points[index], native.Points[index], tolerance);
    }

    private static async Task MatchPoint(Point3d point, double[] expected, double tolerance = 1e-7)
    {
        await Assert.That(point.X).IsEqualTo(expected[0]).Within(tolerance);
        await Assert.That(point.Y).IsEqualTo(expected[1]).Within(tolerance);
        await Assert.That(point.Z).IsEqualTo(expected[2]).Within(tolerance);
    }

    private static async Task MatchDimensions(WireSolveResult3d result, NativeCase native)
    {
        for (var index = 0; index < native.Measurements.Length; index++)
        {
            var actual = result.DimensionValues[index];
            if (native.Measurements[index] is { } value)
                await Assert.That(actual!.Value).IsEqualTo(value).Within(1e-7);
            else
                await Assert.That(actual.HasValue).IsFalse();
        }
    }

    private static NativeCase Read(string name)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "wire_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
        if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
            throw new InvalidDataException("The spatial wire reference must match the SolidCraft pin.");

        return reference.Cases.Single(record => record.Name == name);
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
    private sealed record NativeCase(string Name, bool Ok, int Dof, int[] Failing, int? Oversized, int? OversizedRows,
        double[][] Points, double?[] Measurements, NativeArc[] Arcs, NativeSpline[] Splines);
    private sealed record NativeArc(double[] Center, double[] Normal, double Radius, double Sweep);
    private sealed record NativeSpline(int? Degree, double[][] Samples);
}
