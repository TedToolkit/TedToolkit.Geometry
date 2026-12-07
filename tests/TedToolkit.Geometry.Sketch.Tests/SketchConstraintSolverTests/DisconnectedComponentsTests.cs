using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class DisconnectedComponentsTests
{
    /// <summary>Solves independent axis distances beyond the dense system limits through one fixed anchor.</summary>
    [Test]
    public async Task Should_solve_many_components_sharing_a_fixed_anchor()
    {
        var native = ReadCase("shared-fixed-anchor");
        var points = new SketchPoint2d[native.Count + 1];
        var constraints = new PointConstraint2d[native.Count];
        points[0] = new(new(0, 0), true);
        for (var index = 1; index < points.Length; index++)
        {
            points[index] = new(new(4, index));
            constraints[index - 1] = new(PointConstraintKind.DistanceX, 0, index) { Value = 5 };
        }

        var result = SketchConstraintSolver.Solve(points, constraints);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom);
        var error = 0d;
        for (var index = 1; index < points.Length; index++)
            error = Math.Max(error, CoordinateError(result.Points[index], 5, index));
        await Assert.That(error).IsEqualTo(native.MaxError).Within(1e-7);
    }

    /// <summary>Solves attached points and circle rows together when both circles share a variable radius.</summary>
    [Test]
    public async Task Should_couple_rows_that_share_an_equal_radius()
    {
        var native = ReadCase("shared-free-radius");
        var points = new SketchPoint2d[native.Count + 2];
        var circles = new SketchCircle2d[2 * native.Count];
        var attachments = new PointCurveConstraint2d[circles.Length];
        var equal = new CircleConstraint2d[native.Count];
        var align = new PointConstraint2d[native.Count];
        points[0] = new(new(0, 0), true);
        points[1] = new(new(5, 0), true);
        for (var index = 0; index < native.Count; index++)
        {
            var point = index + 2;
            var firstCircle = 2 * index;
            var secondCircle = firstCircle + 1;
            points[point] = new(new(3, 0));
            circles[firstCircle] = new(0, 2);
            circles[secondCircle] = new(0, 3);
            attachments[firstCircle] = new(PointCurveConstraintKind.OnCurve, 1, new(SketchCurveKind2d.Circle, firstCircle));
            attachments[secondCircle] = new(PointCurveConstraintKind.OnCurve, point, new(SketchCurveKind2d.Circle, secondCircle));
            equal[index] = new(CircleConstraintKind.EqualRadius, firstCircle, secondCircle);
            align[index] = new(PointConstraintKind.Horizontal, 0, point);
        }

        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = circles,
            CircleConstraints = equal,
            PointConstraints = align,
            PointCurveConstraints = attachments,
        });

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom);
        var error = result.Circles.Max(circle => Math.Abs(circle.Radius - 5));
        for (var index = 2; index < points.Length; index++)
            error = Math.Max(error, CoordinateError(result.Points[index], 5, 0));
        await Assert.That(error).IsEqualTo(native.MaxError).Within(1e-7);
    }

    /// <summary>Leaves a shared free coordinate when both endpoints of each distance use that coordinate.</summary>
    [Test]
    public async Task Should_solve_many_distances_on_one_floating_row()
    {
        var native = ReadCase("shared-alignment-cancels-in-the-distance");
        var points = new SketchPoint2d[native.Count + 2];
        var constraints = new PointConstraint2d[1 + 2 * native.Count];
        points[0] = new(new(0, 0), true);
        points[1] = new(new(0, 10));
        constraints[0] = new(PointConstraintKind.Vertical, 0, 1);
        for (var index = 0; index < native.Count; index++)
        {
            var point = index + 2;
            points[point] = new(new(4, 10));
            constraints[1 + 2 * index] = new(PointConstraintKind.Horizontal, 1, point);
            constraints[2 + 2 * index] = new(PointConstraintKind.Distance, 1, point) { Value = 5 };
        }

        var result = SketchConstraintSolver.Solve(points, constraints);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom);
        var error = CoordinateError(result.Points[1], 0, 10);
        for (var index = 2; index < points.Length; index++)
            error = Math.Max(error, CoordinateError(result.Points[index], 5, 10));
        await Assert.That(error).IsEqualTo(native.MaxError).Within(1e-7);
    }

    /// <summary>Checks fixed-coordinate residuals alongside unrelated free-coordinate rows on the same points.</summary>
    [Test]
    public async Task Should_check_constant_rows_without_binding_unmeasured_coordinates()
    {
        var native = ReadCase("constant-row-unmeasured-coordinate");
        var points = new SketchPoint2d[native.Count + 2];
        var constraints = new PointConstraint2d[3 * native.Count];
        points[0] = new(new(0, 0), true);
        points[1] = new(new(5, 0), true);
        for (var index = 0; index < native.Count; index++)
        {
            var point = index + 2;
            var constraint = 3 * index;
            points[point] = new(new(5, 3));
            constraints[constraint] = new(PointConstraintKind.Vertical, 1, point);
            constraints[constraint + 1] = new(PointConstraintKind.DistanceY, 0, point) { Value = 4 };
            constraints[constraint + 2] = new(PointConstraintKind.DistanceX, 0, point) { Value = 5 };
        }

        var result = SketchConstraintSolver.Solve(points, constraints);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom);
        var error = 0d;
        for (var index = 2; index < points.Length; index++)
            error = Math.Max(error, CoordinateError(result.Points[index], 5, 4));
        await Assert.That(error).IsEqualTo(native.MaxError).Within(1e-7);
    }

    /// <summary>Keeps equal-radius rows independent when their circles share a free center.</summary>
    [Test]
    public async Task Should_keep_radius_only_rows_independent_of_a_shared_free_center()
    {
        var native = ReadCase("radius-only-rows-ignore-the-center");
        var points = new SketchPoint2d[] { new(new(1, 2)) };
        var circles = new SketchCircle2d[2 * native.Count];
        var dimensions = new CircleConstraint2d[native.Count];
        var relations = new CurvePairConstraint2d[native.Count];
        for (var index = 0; index < native.Count; index++)
        {
            var first = 2 * index;
            var second = first + 1;
            circles[first] = new(0, 2);
            circles[second] = new(0, 3);
            dimensions[index] = new(CircleConstraintKind.Radius, second) { Value = 5 };
            relations[index] = new(CurvePairConstraintKind.EqualRadius,
                new(SketchCurveKind2d.Circle, first), new(SketchCurveKind2d.Circle, second));
        }

        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = circles,
            CircleConstraints = dimensions,
            CurvePairConstraints = relations,
        });

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom);
        var error = Math.Max(CoordinateError(result.Points[0], 1, 2), result.Circles.Max(circle => Math.Abs(circle.Radius - 5)));
        await Assert.That(error).IsEqualTo(native.MaxError).Within(1e-7);
    }

    /// <summary>Returns authored points and radii from otherwise solvable components when another component fails.</summary>
    [Test]
    public async Task Should_roll_back_every_component_when_one_component_fails()
    {
        var native = ReadCase("component-conflict-rolls-back-all");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 1)), new(new(3, 2)), new(new(10, 0), true)];
        PointConstraint2d[] dimensions =
        [
            new(PointConstraintKind.DistanceX, 0, 1) { Value = 5 },
            new(PointConstraintKind.DistanceX, 0, 2) { Value = 4 },
            new(PointConstraintKind.DistanceX, 3, 2) { Value = 3 },
        ];

        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            PointConstraints = dimensions,
            Circles = new SketchCircle2d[] { new(0, 2) },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 0) { Value = 5 } },
        });

        await Assert.That(dimensions.Length).IsEqualTo(native.Count);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom);
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
        await Assert.That(Math.Abs(result.Circles[0].Radius - 2)).IsEqualTo(native.MaxError);
    }

    private static double CoordinateError(SketchPoint2d point, double x, double y) =>
        Math.Max(Math.Abs(point.Position.X - x), Math.Abs(point.Position.Y - y));

    private static NativeCase ReadCase(string name)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "solver_components.solidcraft.json");
        using var input = File.OpenRead(path);
        var native = JsonSerializer.Deserialize<NativeReference>(input, JsonSerializerOptions.Web);
        if (native?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
            throw new InvalidDataException("The component reference must match the SolidCraft pin.");

        return native.Cases.Single(record => record.Name == name);
    }

    private sealed record NativeCase(string Name, int Count, int? DegreesOfFreedom, double MaxError);

    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
