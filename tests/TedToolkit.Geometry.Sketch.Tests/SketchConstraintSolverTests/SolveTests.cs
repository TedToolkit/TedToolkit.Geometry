using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class SolveTests
{
    /// <summary>Compares solve status, freedoms, points and segment measurements with the pinned SolidCraft solver.</summary>
    [Test]
    public async Task Should_match_the_pinned_solidcraft_constraint_cases()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "point_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<PointConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<SegmentConstraintKind>());
        var reference = JsonSerializer.Deserialize<NativeReference>(input, options)
            ?? throw new InvalidDataException("The native reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(23);

        foreach (var test in reference.Cases)
        {
            var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
            var result = test.Segments is null
                ? SketchConstraintSolver.Solve(points, test.Constraints)
                : SketchConstraintSolver.Solve(points, test.Segments, test.Constraints, test.SegmentConstraints);
            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Points.Length).IsEqualTo(test.Positions.Length).Because(test.Name);
            for (var index = 0; index < result.Points.Length; index++)
            {
                var position = result.Points[index].Position;
                await Assert.That(position.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(position.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            if (test.Segments is not null)
            {
                await Assert.That(result.Segments.Length).IsEqualTo(test.Segments.Length).Because(test.Name);
                for (var index = 0; index < result.Segments.Length; index++)
                {
                    await Assert.That(result.Segments[index]).IsEqualTo(test.Segments[index]).Because(test.Name);
                    await Assert.That(result.GetSegmentLength(index)).IsEqualTo(test.SegmentLengths![index])
                        .Within(1e-7).Because(test.Name);
                }
            }
        }
    }

    /// <summary>Aligns a pair by sharing its least-motion coordinate and reports three independent coordinates.</summary>
    [Test]
    [Arguments(PointConstraintKind.Horizontal, 0d, 0.5d, 10d, 0.5d)]
    [Arguments(PointConstraintKind.Vertical, 5d, 0d, 5d, 1d)]
    public async Task Should_align_a_free_pair_and_count_its_freedom(
        PointConstraintKind kind, double firstX, double firstY, double secondX, double secondY)
    {
        var result = SketchConstraintSolver.Solve(
            [new(new(0, 0)), new(new(10, 1))],
            [new(kind, 0, 1)]);

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(3);
        await Assert.That(result.Points[0].Position).IsEqualTo(new Point2d(firstX, firstY));
        await Assert.That(result.Points[1].Position).IsEqualTo(new Point2d(secondX, secondY));
    }

    /// <summary>Distinguishes the freedoms of free coincident points from a pair anchored by a fixed point.</summary>
    [Test]
    [Arguments(false, 2, 3d, 5d)]
    [Arguments(true, 0, 2d, 3d)]
    public async Task Should_make_a_pair_coincident(bool firstFixed, int freedom, double x, double y)
    {
        var result = SketchConstraintSolver.Solve(
            [new(new(2, 3), firstFixed), new(new(4, 7))],
            [new(PointConstraintKind.Coincident, 0, 1)]);

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(freedom);
        await Assert.That(result.Points[0]).IsEqualTo(new SketchPoint2d(new(x, y), firstFixed));
        await Assert.That(result.Points[1].Position).IsEqualTo(new Point2d(x, y));
    }

    /// <summary>Propagates anchors through different coordinate groups and counts a repeated relation only once.</summary>
    [Test]
    public async Task Should_propagate_anchors_through_connected_point_pairs()
    {
        var result = SketchConstraintSolver.Solve(
            [new(new(2, 3), true), new(new(4, 5)), new(new(6, 7)), new(new(-4, 8))],
            [
                new(PointConstraintKind.Coincident, 0, 1),
                new(PointConstraintKind.Horizontal, 1, 2),
                new(PointConstraintKind.Vertical, 1, 2),
                new(PointConstraintKind.Vertical, 2, 0),
            ]);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(2);
        await Assert.That(result.Points[1].Position).IsEqualTo(new Point2d(2, 3));
        await Assert.That(result.Points[2].Position).IsEqualTo(new Point2d(2, 3));
        await Assert.That(result.Points[3].Position).IsEqualTo(new Point2d(-4, 8));
    }

    /// <summary>Returns all original positions when one coordinate group has incompatible anchors.</summary>
    [Test]
    public async Task Should_preserve_the_whole_input_on_conflict()
    {
        SketchPoint2d[] points = [new(new(1, 2), true), new(new(3, 4)), new(new(5, 6), true), new(new(8, 9))];
        PointConstraint2d[] constraints =
        [
            new(PointConstraintKind.Horizontal, 0, 1),
            new(PointConstraintKind.Horizontal, 1, 2),
            new(PointConstraintKind.Vertical, 0, 3),
        ];

        var result = SketchConstraintSolver.Solve(points, constraints);

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.DegreesOfFreedom).IsNull();
        for (var index = 0; index < points.Length; index++)
            await Assert.That(result.Points[index]).IsEqualTo(points[index]);

        points[1] = default;
        await Assert.That(result.Points[1].Position).IsEqualTo(new Point2d(3, 4));
    }

    /// <summary>Rejects invalid geometry, point indices and relation values before producing any solution.</summary>
    [Test]
    public async Task Should_refuse_invalid_inputs()
    {
        SketchPoint2d[] point = [new(new(0, 0))];
        await Assert.That(() => SketchConstraintSolver.Solve(point, [new(PointConstraintKind.Horizontal, 0, -1)]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(point, [new((PointConstraintKind)100, 0, 0)]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve([new(new(double.NaN, 0))], []))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Opens a coincident seed to satisfy a positive distance with one anchored point.</summary>
    [Test]
    public async Task Should_open_a_collapsed_distance()
    {
        var result = SketchConstraintSolver.Solve(
            [new(new(0, 0), true), new(new(0, 0))],
            [new(PointConstraintKind.Distance, 0, 1) { Value = 5 }]);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(1);
        await Assert.That(result.Points[0].Position).IsEqualTo(new Point2d(0, 0));
        await Assert.That(result.Points[1].Position.DistanceTo(result.Points[0].Position)).IsEqualTo(5).Within(1e-9);
    }

    /// <summary>Counts a duplicate equation once and leaves unrelated coordinates free.</summary>
    [Test]
    public async Task Should_count_the_rank_of_repeated_distances()
    {
        var distance = new PointConstraint2d(PointConstraintKind.Distance, 0, 1) { Value = 5 };
        var result = SketchConstraintSolver.Solve(
            [new(new(0, 0), true), new(new(4, 0)), new(new(7, 8))],
            [distance, distance]);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(3);
        await Assert.That(result.Points[1].Position.X).IsEqualTo(5).Within(1e-9);
        await Assert.That(result.Points[2].Position).IsEqualTo(new Point2d(7, 8));
    }

    /// <summary>Returns the original positions if the distance iteration cannot satisfy both target lengths.</summary>
    [Test]
    public async Task Should_keep_the_original_points_if_distances_disagree()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0))];
        PointConstraint2d[] distances =
        [
            new(PointConstraintKind.Distance, 0, 1) { Value = 5 },
            new(PointConstraintKind.Distance, 0, 1) { Value = 6 },
        ];
        var result = SketchConstraintSolver.Solve(points, distances);
        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Points[1]).IsEqualTo(points[1]);
    }

    /// <summary>Honors cancellation before work and rejects an invalid target length.</summary>
    [Test]
    public async Task Should_observe_cancellation_and_validate_distance()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(4, 0))];
        var distance = new PointConstraint2d(PointConstraintKind.Distance, 0, 1) { Value = -1 };
        await Assert.That(() => SketchConstraintSolver.Solve(points, [distance]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(points, [], new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Returns the original geometry when the distance row limit is exceeded.</summary>
    [Test]
    public async Task Should_preserve_points_when_the_distance_budget_is_exceeded()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0))];
        var distance = new PointConstraint2d(PointConstraintKind.Distance, 0, 1) { Value = 5 };
        var result = SketchConstraintSolver.Solve(points, Enumerable.Repeat(distance, 16_001).ToArray());

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.ExceededSolveBudget).IsTrue();
        await Assert.That(result.FailingConstraints.IsEmpty).IsTrue();
        await Assert.That(result.Points[1]).IsEqualTo(points[1]);
    }

    /// <summary>Preserves points when an axis distance conflicts with an existing alignment.</summary>
    [Test]
    [Arguments(PointConstraintKind.DistanceX, PointConstraintKind.Vertical)]
    [Arguments(PointConstraintKind.DistanceY, PointConstraintKind.Horizontal)]
    public async Task Should_preserve_points_when_axis_distance_conflicts_with_alignment(
        PointConstraintKind distance, PointConstraintKind alignment)
    {
        SketchPoint2d[] points = [new(new(2, 3)), new(new(4, 5), true)];
        var result = SketchConstraintSolver.Solve(points, [new(distance, 0, 1) { Value = 1 }, new(alignment, 0, 1)]);

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Points[0]).IsEqualTo(points[0]);
        await Assert.That(result.Points[1]).IsEqualTo(points[1]);
    }

    /// <summary>Keeps unmeasured coordinates outside the dense budget and leaves them free.</summary>
    [Test]
    public async Task Should_only_allocate_active_coordinates_for_axis_distances()
    {
        var points = new SketchPoint2d[34];
        var distances = new PointConstraint2d[33];
        points[0] = new(new(0, 0), true);
        for (var index = 1; index < points.Length; index++)
        {
            points[index] = new(new(4, index));
            distances[index - 1] = new(PointConstraintKind.DistanceX, 0, index) { Value = 5 };
        }

        var result = SketchConstraintSolver.Solve(points, distances);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(distances.Length);
        for (var index = 1; index < points.Length; index++)
        {
            await Assert.That(result.Points[index].Position.X).IsEqualTo(5).Within(1e-9);
            await Assert.That(result.Points[index].Position.Y).IsEqualTo(points[index].Position.Y);
        }
    }

    /// <summary>Retains finite segment bindings and reads lengths from the resulting positions.</summary>
    [Test]
    public async Task Should_measure_the_segment_after_a_point_solve()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(1, 4)), new(new(0, 7), true)];
        SketchSegment2d[] segments = [new(0, 1)];
        var xDistance = new PointConstraint2d(PointConstraintKind.DistanceX, 0, 1) { Value = 3 };

        var result = SketchConstraintSolver.Solve(points, segments, [xDistance], []);
        segments[0] = new(0, 2);

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(1);
        await Assert.That(result.Segments[0]).IsEqualTo(new SketchSegment2d(0, 1));
        await Assert.That(result.GetSegmentLength(0)).IsEqualTo(5).Within(1e-9);
    }

    /// <summary>Rejects invalid endpoint bindings, segment indices and target lengths.</summary>
    [Test]
    public async Task Should_refuse_invalid_segment_inputs()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(1, 0))];
        await Assert.That(() => SketchConstraintSolver.Solve(points, [new(0, 0)], [], []))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(points, [new(0, 2)], [], []))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(points, [new(0, 1)], [], [new(SegmentConstraintKind.Length, 1)]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(points, [new(0, 1)], [],
            [new(SegmentConstraintKind.Length, 0) { Value = double.NaN }])).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Compares circle solve status, freedoms, centers and measured sizes with pinned SolidCraft.</summary>
    [Test]
    public async Task Should_match_the_pinned_solidcraft_circle_cases()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "circle_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<PointConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<CircleConstraintKind>());
        var reference = JsonSerializer.Deserialize<NativeCircleReference>(input, options)
            ?? throw new InvalidDataException("The native circle reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(9);

        foreach (var test in reference.Cases)
        {
            var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
            var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
            {
                Circles = test.Circles,
                PointConstraints = test.PointConstraints,
                CircleConstraints = test.CircleConstraints,
            });

            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Points.Length).IsEqualTo(test.Positions.Length).Because(test.Name);
            for (var index = 0; index < result.Points.Length; index++)
            {
                var position = result.Points[index].Position;
                await Assert.That(position.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(position.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            await Assert.That(result.Circles.Length).IsEqualTo(test.Dimensions.Length).Because(test.Name);
            for (var index = 0; index < result.Circles.Length; index++)
            {
                var circle = result.Circles[index];
                await Assert.That(circle.Center).IsEqualTo(test.Circles[index].Center).Because(test.Name);
                await Assert.That(circle.IsFixed).IsEqualTo(test.Circles[index].IsFixed).Because(test.Name);
                await Assert.That(circle.Radius).IsEqualTo(test.Dimensions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(result.GetCircleDiameter(index)).IsEqualTo(test.Dimensions[index][1]).Within(1e-7)
                    .Because(test.Name);
            }
        }
    }

    /// <summary>Solves segment geometry and a circle bound to its endpoint in one request.</summary>
    [Test]
    public async Task Should_solve_a_circle_bound_to_a_segment_endpoint()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 1))];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            Circles = new SketchCircle2d[] { new(1, 2) },
            SegmentConstraints = new SegmentConstraint2d[]
            {
                new(SegmentConstraintKind.Horizontal, 0),
                new(SegmentConstraintKind.Length, 0) { Value = 5 },
            },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Diameter, 0) { Value = 8 } },
        });

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(result.Points[result.Circles[0].Center].Position.X).IsEqualTo(5).Within(1e-9);
        await Assert.That(result.Points[result.Circles[0].Center].Position.Y).IsEqualTo(0);
        await Assert.That(result.GetCircleDiameter(0)).IsEqualTo(8).Within(1e-9);
    }

    /// <summary>Returns the authored radius when a separate point relation fails.</summary>
    [Test]
    public async Task Should_preserve_radii_when_point_constraints_conflict()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(3, 4), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 3, true), new(1, 4) },
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Distance, 0, 1) { Value = 7 } },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 1) { Value = 10 } },
        });

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Points[0]).IsEqualTo(points[0]);
        await Assert.That(result.Circles[1].Radius).IsEqualTo(4);
    }

    /// <summary>Reuses the minimum radius returned by a zero driving dimension in a later solve.</summary>
    [Test]
    public async Task Should_reuse_a_circle_at_the_solved_radius_floor()
    {
        SketchPoint2d[] points = [new(new(0, 0), true)];
        var zero = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 2) },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 0) },
        });
        var reopened = SketchConstraintSolver.Solve(new SketchSolveRequest2d(zero.Points.AsSpan())
        {
            Circles = zero.Circles.AsSpan(),
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 0) { Value = 1 } },
        });

        await Assert.That(zero.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(zero.Circles[0].Radius).IsEqualTo(1e-9);
        await Assert.That(reopened.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(reopened.Circles[0].Radius).IsEqualTo(1);
    }

    /// <summary>Rejects invalid circle bindings, radii and second operands.</summary>
    [Test]
    public async Task Should_refuse_invalid_circle_inputs()
    {
        SketchPoint2d[] points = [new(new(0, 0))];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(1, 2) },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 0) },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 2) },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.EqualRadius, 0, 1) },
        })).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Compares arc endpoints, bindings, dimensions and freedom with the pinned SolidCraft solver.</summary>
    [Test]
    public async Task Should_match_the_pinned_solidcraft_arc_cases()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "arc_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<ArcConstraintKind>());
        var reference = JsonSerializer.Deserialize<NativeArcReference>(input, options)
            ?? throw new InvalidDataException("The native arc reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(10);

        foreach (var test in reference.Cases)
        {
            var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
            var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
            {
                Arcs = new SketchArc2d[] { new(0, 1, 2, IsFixed: test.IsFixed) },
                ArcConstraints = test.Constraints,
            });

            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Arcs[0]).IsEqualTo(test.Binding).Because(test.Name);
            for (var index = 0; index < result.Points.Length; index++)
            {
                var position = result.Points[index].Position;
                await Assert.That(position.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(position.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            var (radius, diameter, sweep, length) = result.GetArcDimensions(0);
            await Assert.That(radius).IsEqualTo(test.Dimensions[0]).Within(1e-7).Because(test.Name);
            await Assert.That(diameter).IsEqualTo(test.Dimensions[1]).Within(1e-7).Because(test.Name);
            if (test.Dimensions[0] > 1e-9)
                await Assert.That(sweep).IsEqualTo(test.Dimensions[2]).Within(1e-7).Because(test.Name);
            else
                await Assert.That(radius).IsLessThanOrEqualTo(1e-9).Because(test.Name);
            await Assert.That(length).IsEqualTo(test.Dimensions[3]).Within(1e-7).Because(test.Name);
        }
    }

    /// <summary>Solves an arc sweep and the length of its shared radial segment together.</summary>
    [Test]
    public async Task Should_solve_an_arc_and_its_shared_radial_segment()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 1)), new(new(1, 4))];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            Arcs = new SketchArc2d[] { new(0, 1, 2) },
            SegmentConstraints = new SegmentConstraint2d[]
            {
                new(SegmentConstraintKind.Horizontal, 0),
                new(SegmentConstraintKind.Length, 0) { Value = 5 },
            },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Sweep, 0, Math.PI / 2) },
        });

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(result.GetSegmentLength(0)).IsEqualTo(5).Within(1e-9);
        await Assert.That(result.Points[2].Position.X).IsEqualTo(0).Within(1e-9);
        await Assert.That(result.Points[2].Position.Y).IsEqualTo(5).Within(1e-9);
    }

    /// <summary>Preserves a circle's radius when an arc dimension conflicts with locked points.</summary>
    [Test]
    public async Task Should_keep_original_circles_when_an_arc_conflicts()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(5, 0)), new(new(0, 5))];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 2) },
            Arcs = new SketchArc2d[] { new(0, 1, 2, IsFixed: true) },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 0) { Value = 8 } },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Sweep, 0, -Math.PI / 2) },
        });

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Arcs[0]).IsEqualTo(new SketchArc2d(0, 1, 2, IsFixed: true));
        await Assert.That(result.Circles[0].Radius).IsEqualTo(2);
    }

    /// <summary>Rejects invalid arc bindings and sweep values outside the authored sweep range.</summary>
    [Test]
    public async Task Should_refuse_invalid_arc_inputs()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(5, 0)), new(new(0, 5))];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Arcs = new SketchArc2d[] { new(0, 1, 1) },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Arcs = new SketchArc2d[] { new(0, 1, 2) },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Sweep, 0, Math.Tau) },
        })).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Compares segment relations, angles, points and freedom with the pinned SolidCraft solver.</summary>
    [Test]
    public async Task Should_match_the_pinned_solidcraft_segment_relation_cases()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "segment_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SegmentConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<SegmentRelationKind>());
        var reference = JsonSerializer.Deserialize<NativeSegmentReference>(input, options)
            ?? throw new InvalidDataException("The native segment reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(19);

        foreach (var test in reference.Cases)
        {
            var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
            var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
            {
                Segments = test.Segments,
                SegmentConstraints = test.Constraints,
                SegmentRelations = test.Relations,
            });

            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Points.Length).IsEqualTo(test.Positions.Length).Because(test.Name);
            for (var index = 0; index < result.Points.Length; index++)
            {
                var position = result.Points[index].Position;
                await Assert.That(position.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(position.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            for (var index = 0; index < result.Segments.Length; index++)
            {
                var angle = result.GetSegmentAngle(index, Math.Tau);
                await Assert.That(Math.IEEERemainder(angle - test.AxisAngles[index], Math.Tau)).IsEqualTo(0).Within(1e-7)
                    .Because(test.Name);
            }

            for (var index = 0; index < test.IncludedAngles.Length; index++)
            {
                var angle = result.GetSegmentAngleBetween(0, 1, flip: index == 1);
                await Assert.That(Math.IEEERemainder(angle - test.IncludedAngles[index], Math.Tau)).IsEqualTo(0).Within(1e-7)
                    .Because(test.Name);
            }
        }
    }

    /// <summary>Rejects an authored mirror axis whose endpoints occupy the same position.</summary>
    [Test]
    public async Task Should_require_a_line_symmetry_axis_with_a_direction()
    {
        SketchPoint2d[] points = [new(new(-2, 0)), new(new(-1, 3)), new(new(2, 0)),
            new(new(1, 3)), new(new(0, 0)), new(new(0, 0))];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1), new(2, 3), new(4, 5) },
            SegmentRelations = new SegmentRelation2d[] { new(SegmentRelationKind.Symmetric, 0, 1) { Axis = 2 } },
        })).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Reports the same direction on the revolution selected for a reference measurement.</summary>
    [Test]
    public async Task Should_measure_axis_angle_near_the_requested_revolution()
    {
        var result = SketchConstraintSolver.Solve(
            [new(new(0, 0), true), new(new(0, -5), true)], [new(0, 1)], [], []);

        await Assert.That(result.GetSegmentAngle(0)).IsEqualTo(-Math.PI / 2).Within(1e-12);
        await Assert.That(result.GetSegmentAngle(0, Math.Tau)).IsEqualTo(3 * Math.PI / 2).Within(1e-12);
    }

    /// <summary>Rejects invalid operands and nonfinite axis or included angle dimensions.</summary>
    [Test]
    public async Task Should_refuse_invalid_segment_relations()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(5, 0)), new(new(0, 5))];
        SketchSegment2d[] segments = [new(0, 1), new(0, 2)];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = segments,
            SegmentRelations = new SegmentRelation2d[] { new(SegmentRelationKind.Parallel, 0, 2) },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = segments,
            SegmentRelations = new SegmentRelation2d[] { new(SegmentRelationKind.Angle, 0, 1) { Value = double.NaN } },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(points, segments, [],
            [new(SegmentConstraintKind.Angle, 0) { Value = double.PositiveInfinity }]))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Compares point and curve constraints, measured fractions and distances with pinned SolidCraft.</summary>
    [Test]
    public async Task Should_match_the_pinned_solidcraft_point_curve_cases()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "point_curve_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SketchCurveKind2d>());
        options.Converters.Add(new JsonStringEnumConverter<PointCurveConstraintKind>());
        var reference = JsonSerializer.Deserialize<NativePointCurveReference>(input, options)
            ?? throw new InvalidDataException("The native point and curve reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(14);

        foreach (var test in reference.Cases)
        {
            var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
            SketchSegment2d[] segments = test.CurveKind == SketchCurveKind2d.Segment
                ? [test.Binding.Deserialize<SketchSegment2d>(options)] : [];
            SketchArc2d[] arcs = test.CurveKind == SketchCurveKind2d.Arc
                ? [test.Binding.Deserialize<SketchArc2d>(options)] : [];
            var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
            {
                Segments = segments,
                Arcs = arcs,
                PointCurveConstraints = test.Relations,
            });

            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Points.Length).IsEqualTo(test.Positions.Length).Because(test.Name);
            for (var index = 0; index < result.Points.Length; index++)
            {
                var position = result.Points[index].Position;
                await Assert.That(position.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(position.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            var quarter = result.GetPointAlong(new(test.CurveKind, 0), 0.25);
            await Assert.That(quarter.X).IsEqualTo(test.Quarter[0]).Within(1e-7).Because(test.Name);
            await Assert.That(quarter.Y).IsEqualTo(test.Quarter[1]).Within(1e-7).Because(test.Name);
            if (test.LineDistance is { } gap)
                await Assert.That(result.GetPointLineDistance(2, 0)).IsEqualTo(gap).Within(1e-7).Because(test.Name);
        }
    }

    /// <summary>Solves a line's direction and length when a fixed point drives the line distance.</summary>
    [Test]
    public async Task Should_move_a_segment_to_satisfy_a_fixed_points_line_distance()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 2)), new(new(3, 0), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            SegmentConstraints = new SegmentConstraint2d[] { new(SegmentConstraintKind.Length, 0) { Value = 5 } },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.LineDistance, 2, new(SketchCurveKind2d.Segment, 0)) { Value = 2.4 },
            },
        });

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(result.Points[1].Position.X).IsEqualTo(3).Within(1e-8);
        await Assert.That(result.Points[1].Position.Y).IsEqualTo(4).Within(1e-8);
        await Assert.That(result.GetPointLineDistance(2, 0)).IsEqualTo(2.4).Within(1e-9);
    }

    /// <summary>Rejects an invalid fraction, a curve's own endpoint as a fractional point, and an invalid support kind.</summary>
    [Test]
    public async Task Should_refuse_invalid_point_curve_operands()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(5, 0)), new(new(0, 5))];
        var curve = new SketchCurveRef2d(SketchCurveKind2d.Segment, 0);
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.PointAlong, 2, curve) { Value = 1.5 },
            },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.PointAlong, 1, curve) { Value = 0.5 },
            },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Arcs = new SketchArc2d[] { new(0, 1, 2) },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.LineDistance, 2, new(SketchCurveKind2d.Arc, 0)) { Value = 2 },
            },
        })).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Compares coupled point and round-curve solves and measurements with pinned SolidCraft.</summary>
    [Test]
    public async Task Should_match_the_pinned_solidcraft_round_point_cases()
    {
        var reference = ReadRoundPointReference();
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(10);

        foreach (var test in reference.Cases.Where(test => test.Name != NegativeRadiusCase))
        {
            var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
            var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
            {
                Circles = test.Circles,
                Arcs = test.Arcs,
                CircleConstraints = test.Dimensions,
                PointCurveConstraints = test.Relations,
            });

            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Points.Length).IsEqualTo(test.Positions.Length).Because(test.Name);
            for (var index = 0; index < result.Points.Length; index++)
            {
                var point = result.Points[index].Position;
                await Assert.That(point.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(point.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            await Assert.That(result.Circles.Length).IsEqualTo(test.Radii.Length).Because(test.Name);
            for (var index = 0; index < result.Circles.Length; index++)
                await Assert.That(result.Circles[index].Radius).IsEqualTo(test.Radii[index]).Within(1e-7).Because(test.Name);

            var relation = test.Relations[0];
            var gap = result.GetPointRoundDistance(relation.Point, relation.Curve, relation.Inside);
            var quarter = result.GetPointAlong(relation.Curve, 0.25);
            await Assert.That(gap).IsEqualTo(test.Gap).Within(1e-7).Because(test.Name);
            await Assert.That(quarter.X).IsEqualTo(test.Quarter[0]).Within(1e-7).Because(test.Name);
            await Assert.That(quarter.Y).IsEqualTo(test.Quarter[1]).Within(1e-7).Because(test.Name);
        }
    }

    /// <summary>Counts an unrelated circle radius as free when another radius moves under a point constraint.</summary>
    [Test]
    public async Task Should_keep_the_unrelated_radius_free_when_a_point_drives_a_circle()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 0), true), new(new(10, 0), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 2), new(2, 4) },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.OnCurve, 1, new(SketchCurveKind2d.Circle, 0)),
            },
        });

        await Assert.That(result.DegreesOfFreedom).IsEqualTo(1);
        await Assert.That(result.Circles[0].Radius).IsEqualTo(5).Within(1e-9);
        await Assert.That(result.Circles[1].Radius).IsEqualTo(4);
    }

    /// <summary>Refuses a driven outside gap that would require a negative radius at the locked positions.</summary>
    [Test]
    public async Task Should_refuse_an_outside_gap_that_requires_a_negative_radius()
    {
        var native = ReadRoundPointReference().Cases.Single(test => test.Name == NegativeRadiusCase);
        var points = Array.ConvertAll(native.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = native.Circles,
            PointCurveConstraints = native.Relations,
        });

        await Assert.That(native.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(native.Gap).IsEqualTo(-1).Within(1e-7);
        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Circles[0].Radius).IsEqualTo(native.Circles[0].Radius);
    }

    private const string NegativeRadiusCase = "outside-gap-requires-negative-radius";

    private static NativeRoundPointReference ReadRoundPointReference()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "round_point_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SketchCurveKind2d>());
        options.Converters.Add(new JsonStringEnumConverter<CircleConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<PointCurveConstraintKind>());
        return JsonSerializer.Deserialize<NativeRoundPointReference>(input, options)
            ?? throw new InvalidDataException("The native point and round-curve reference is empty.");
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);

    private sealed record NativeCase(string Name, NativePoint[] Points, PointConstraint2d[] Constraints,
        int? DegreesOfFreedom, double[][] Positions, SketchSegment2d[]? Segments, SegmentConstraint2d[]? SegmentConstraints,
        double[]? SegmentLengths);

    private sealed record NativeReference(string Commit, NativeCase[] Cases);

    private sealed record NativeCircleCase(string Name, NativePoint[] Points, PointConstraint2d[] PointConstraints,
        SketchCircle2d[] Circles, CircleConstraint2d[] CircleConstraints, int? DegreesOfFreedom, double[][] Positions,
        double[][] Dimensions);

    private sealed record NativeCircleReference(string Commit, NativeCircleCase[] Cases);

    private sealed record NativeArcCase(string Name, NativePoint[] Points, bool IsFixed, ArcConstraint2d[] Constraints,
        int? DegreesOfFreedom, double[][] Positions, SketchArc2d Binding, double[] Dimensions);

    private sealed record NativeArcReference(string Commit, NativeArcCase[] Cases);

    private sealed record NativeSegmentCase(string Name, NativePoint[] Points, SketchSegment2d[] Segments,
        SegmentConstraint2d[] Constraints, SegmentRelation2d[] Relations, int? DegreesOfFreedom, double[][] Positions,
        double[] AxisAngles, double[] IncludedAngles);

    private sealed record NativeSegmentReference(string Commit, NativeSegmentCase[] Cases);

    private sealed record NativePointCurveCase(string Name, NativePoint[] Points, SketchCurveKind2d CurveKind,
        JsonElement Binding, PointCurveConstraint2d[] Relations, int? DegreesOfFreedom, double[][] Positions,
        double[] Quarter, double? LineDistance);

    private sealed record NativePointCurveReference(string Commit, NativePointCurveCase[] Cases);

    private sealed record NativeRoundPointCase(string Name, NativePoint[] Points, SketchCircle2d[] Circles,
        SketchArc2d[] Arcs, CircleConstraint2d[] Dimensions, PointCurveConstraint2d[] Relations, int? DegreesOfFreedom,
        double[][] Positions, double[] Radii, double Gap, double[] Quarter);

    private sealed record NativeRoundPointReference(string Commit, NativeRoundPointCase[] Cases);
}
