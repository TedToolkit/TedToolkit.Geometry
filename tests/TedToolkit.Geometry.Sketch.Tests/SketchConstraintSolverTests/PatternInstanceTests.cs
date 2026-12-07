using System.Collections.Immutable;
using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class PatternInstanceTests
{
    [Test]
    public async Task Should_keep_a_surviving_instances_identity_and_attachment_through_resize()
    {
        var native = NativeCase.Read("resize-preserves-attached-instance");
        SketchPoint2d[] points = [new(new(2, 3), true), new(new(8, 6))];
        var pattern = SketchPattern2d.Create([0], [], Layout(2, 6).AsSpan());
        var before = pattern.Instantiate(new(points));
        var retired = before.Instances[0];
        var kept = before.Instances[1];
        var keptPoint = kept.Points.Single().Copy;
        var authored = new SketchSolveRequest2d(points)
        {
            PointConstraints =
            [
                new(PointConstraintKind.Vertical, retired.Points.Single().Copy, 0),
                new(PointConstraintKind.Vertical, keptPoint, 1),
                new(PointConstraintKind.DistanceY, keptPoint, 1) { Value = 3 },
            ],
            ConstraintOrder = [new(SketchConstraintFamily2d.Point, 2), new(SketchConstraintFamily2d.Point, 0), new(SketchConstraintFamily2d.Point, 1)],
        };
        var shrunk = pattern.WithPlacements(Layout(1, 11).AsSpan());
        var middle = shrunk.Instantiate(new(points));
        var middleInstance = middle.Instances.Single();
        var middleAuthored = middle.RemapConstraintsFrom(before, authored);
        var authoredOrder = middleAuthored.ConstraintOrder.ToArray();
        var middleResult = SketchConstraintSolver.Solve(middle.CreateRequest(middleAuthored));
        var expanded = shrunk.WithPlacements(Layout(2, 11).AsSpan()).Instantiate(new(points));
        var expandedCopy = expanded.Instances.Single(instance => instance.Id == kept.Id).Points.Single().Copy;
        var expandedResult = SketchConstraintSolver.Solve(expanded.CreateRequest(expanded.RemapConstraintsFrom(middle, middleAuthored)));

        await Assert.That(middleInstance.Id == kept.Id).IsEqualTo(native.Retained);
        await Assert.That(middleInstance.Points.Single().Copy).IsNotEqualTo(kept.Points.Single().Copy);
        await Assert.That(expanded.Instances[0].Id != retired.Id).IsEqualTo(native.Replaced);
        await Assert.That(expanded.Instances.Length).IsEqualTo(native.Count);
        await Assert.That(middleResult.Succeeded).IsTrue();
        await Assert.That(expandedResult.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(expandedResult.Points[expandedCopy].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-7);
        await Assert.That(expandedResult.Points[1].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-7);
        await Assert.That(middleResult.Points[1].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-7);
        await Assert.That(before.Instances.Length).IsEqualTo(3);
        await Assert.That(authoredOrder.Select(address => address.Index).SequenceEqual(new[] { 1, 0 })).IsTrue();

        static ImmutableArray<SketchPatternPlacement2d> Layout(int rows, double spacing) => SketchPatterns2d.Rectangular(
            SketchPatternRow2d.FromCountAndSpacing(2, spacing), new(new(1, 0)), SketchPatternRow2d.FromCountAndSpacing(rows, 7));
    }

    [Test]
    public async Task Should_rebind_curve_operands_and_secondary_reference_roles()
    {
        var basis = new SketchSolveRequest2d([new(new(0, 0)), new(new(2, 0)), new(new(0, 2)), new(new(4, 0))])
        {
            Segments = [new(2, 3), new(0, 3)], Circles = [new(0, 2)], Arcs = [new(0, 1, 2)],
        };
        var segment = new SketchCurveRef2d(SketchCurveKind2d.Segment, 0);
        var circle = new SketchCurveRef2d(SketchCurveKind2d.Circle, 0);
        var arc = new SketchCurveRef2d(SketchCurveKind2d.Arc, 0);
        var slots = SketchPatterns2d.Circular(0, 3, Math.Tau);
        var pattern = SketchPattern2d.Create([], [segment, circle, arc], slots.AsSpan());
        var previous = pattern.Instantiate(basis);
        var current = pattern.WithPlacements([slots[1]]).Instantiate(basis);
        var retired = previous.Instances[0];
        var kept = previous.Instances[1];
        var updated = current.Instances.Single();
        var keptLine = kept.Curves[0].Copy;
        var keptCircle = kept.Curves[1].Copy;
        var keptArc = kept.Curves[2].Copy;
        var keptPoint = kept.Points[0].Copy;
        var retiredLine = retired.Curves[0].Copy;
        var mappedLine = updated.Curves[0].Copy;
        var mappedCircle = updated.Curves[1].Copy;
        var mappedArc = updated.Curves[2].Copy;
        var mappedPoint = updated.Points[0].Copy;
        var authored = new SketchSolveRequest2d
        {
            SegmentConstraints = [new(SegmentConstraintKind.Length, retiredLine.Index), new(SegmentConstraintKind.Length, keptLine.Index)],
            SegmentRelations = [new(SegmentRelationKind.Symmetric, 0, 1) { Axis = keptLine.Index }],
            CircleConstraints = [new(CircleConstraintKind.EqualRadius, 0, keptCircle.Index)],
            ArcConstraints = [new(ArcConstraintKind.Radius, keptArc.Index, 2)],
            PointCurveConstraints = [new(PointCurveConstraintKind.Symmetric, 0, keptLine) { OtherPoint = keptPoint }],
            CurvePairConstraints = [new(CurvePairConstraintKind.EqualRadius, keptArc, keptCircle)],
            PatternPoints =
            [
                new(0, 3) { Center = keptPoint, FirstDirection = new(keptLine.Index, new(2, 1)) },
                new(0, 3) { SecondDirection = new(retiredLine.Index, new(0, 2)) },
            ],
        };
        var remapped = current.RemapConstraintsFrom(previous, authored);
        var segmentOperands = (remapped.SegmentConstraints.Length, remapped.SegmentConstraints[0].Segment, remapped.SegmentRelations[0].Axis);
        var roundOperands = (remapped.CircleConstraints[0].Second, remapped.ArcConstraints[0].Arc);
        var pointCurveOperands = (remapped.PointCurveConstraints[0].OtherPoint, remapped.PointCurveConstraints[0].Curve);
        var curvePairOperands = (remapped.CurvePairConstraints[0].First, remapped.CurvePairConstraints[0].Second);
        var patternOperands = (remapped.PatternPoints.Length, remapped.PatternPoints[0].Center, remapped.PatternPoints[0].FirstDirection!.Value.Segment);

        await Assert.That(segmentOperands).IsEqualTo((1, mappedLine.Index, mappedLine.Index));
        await Assert.That(roundOperands).IsEqualTo((mappedCircle.Index, mappedArc.Index));
        await Assert.That(pointCurveOperands).IsEqualTo((mappedPoint, mappedLine));
        await Assert.That(curvePairOperands).IsEqualTo((mappedArc, mappedCircle));
        await Assert.That(patternOperands).IsEqualTo((1, mappedPoint, mappedLine.Index));
    }

    [Test]
    public async Task Should_reuse_shared_point_copies_and_follow_circle_size_and_arc_orientation()
    {
        var native = NativeCase.Read("copies-share-defining-points-and-arc-sense");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 0), true), new(new(0, 3), true), new(new(-3, 3), true), new(new(7, 1), true)];
        var pattern = SketchPattern2d.Create([2, 4],
            [new(SketchCurveKind2d.Arc, 0), new(SketchCurveKind2d.Segment, 0), new(SketchCurveKind2d.Circle, 0)],
            SketchPatterns2d.Circular(0, 2, Math.PI / 2).AsSpan());
        SketchSegment2d[] segments = [new(2, 3)];
        SketchCircle2d[] circles = [new(0, 2)];
        SketchArc2d[] arcs = [new(0, 1, 2)];
        var initial = pattern.Instantiate(new(points) { Segments = segments, Circles = circles, Arcs = arcs });
        arcs[0] = arcs[0] with { IsReversed = true };
        var edited = pattern.Instantiate(new(points) { Segments = segments, Circles = circles, Arcs = arcs });
        var solved = SketchConstraintSolver.Solve(edited.CreateRequest(new()
        {
            CircleConstraints = [new(CircleConstraintKind.Radius, 0) { Value = 4 }],
            ConstraintOrder = [new(SketchConstraintFamily2d.Circle, 0)],
        }));

        var instance = edited.Instances.Single();
        var copiedArc = solved.Arcs[instance.Curves[0].Copy.Index];
        var copiedLine = solved.Segments[instance.Curves[1].Copy.Index];
        var copiedCircle = solved.Circles[instance.Curves[2].Copy.Index];
        await Assert.That(solved.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(instance.Points.Length).IsEqualTo(native.Count);
        await Assert.That(copiedArc.Start).IsEqualTo(instance.Points.Single(point => point.Seed == 1).Copy);
        await Assert.That(copiedArc.End == copiedLine.Start && copiedArc.Center == copiedCircle.Center).IsEqualTo(native.Retained);
        await Assert.That(copiedArc.IsReversed).IsEqualTo(native.Replaced);
        await Assert.That(initial.Arcs[1].IsReversed).IsFalse();
        await Assert.That(initial.Instances[0].Id).IsEqualTo(instance.Id);
        await Assert.That(copiedCircle.Radius).IsEqualTo(native.Radius).Within(1e-7);
        for (var index = 0; index < instance.Points.Length; index++)
            await Assert.That(solved.Points[instance.Points[index].Copy].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-7);
    }

    /// <summary>Copies rigidly transformed conics, ellipses, and spline definitions and drives a copied semiaxis.</summary>
    [Test]
    public async Task Should_copy_freeform_bindings_and_follow_the_ellipse_minor_radius()
    {
        var native = NativeCase.Read("copies-follow-free-form-shape-and-defining-points");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 0), true), new(new(0, 4), true), new(new(-3, 0), true),
            new(new(2, 1), true), new(new(-1, 4), true), new(new(-2, 1), true)];
        SketchCurveRef2d[] seeds = [new(SketchCurveKind2d.Conic, 0), new(SketchCurveKind2d.Ellipse, 0),
            new(SketchCurveKind2d.ControlSpline, 0), new(SketchCurveKind2d.FitSpline, 0)];
        var pattern = SketchPattern2d.Create([], seeds, SketchPatterns2d.Circular(0, 2, Math.PI / 2).AsSpan());
        var request = new SketchSolveRequest2d(points)
        {
            Conics = [new(1, 2, 3, .65)],
            Ellipses = [new(0, 1, 1.25)],
            ControlSplines = [new([1, 2, 3], 2)],
            FitSplines = [new([1, 2, 3]) { TangentHandles = [4, 5, 6] }],
            EllipseRadii = [new(0, 1.75)],
            ConstraintOrder = [new(SketchConstraintFamily2d.EllipseRadius, 0)],
        };
        var first = pattern.Instantiate(request with { Conics = new SketchConic2d[] { new(1, 2, 3, .5) } });
        var updated = pattern.Instantiate(request);
        var result = SketchConstraintSolver.Solve(updated.CreateRequest(request));
        var released = SketchConstraintSolver.Solve(updated.CreateRequest(request, retainAssociation: false));
        var instance = updated.Instances.Single();
        int[] pointOrder = [1, 2, 3, 0, 4, 5, 6];
        var copies = Array.ConvertAll(pointOrder, seed => instance.Points.Single(pair => pair.Seed == seed).Copy);
        var conic = result.Conics[instance.Curves[0].Copy.Index];
        var ellipseIndex = instance.Curves[1].Copy.Index;
        var ellipse = result.Ellipses[ellipseIndex];
        var control = result.ControlSplines[instance.Curves[2].Copy.Index];
        var fit = result.FitSplines[instance.Curves[3].Copy.Index];

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
        await Assert.That(instance.Points.Length).IsEqualTo(native.Count);
        await Assert.That(instance.Id == first.Instances[0].Id).IsEqualTo(native.Retained);
        await Assert.That(first.Conics[1].Rho).IsEqualTo(.5);
        await Assert.That(conic == new SketchConic2d(copies[0], copies[1], copies[2], .65) &&
            control.Points.SequenceEqual(copies[..3]) && control.Degree == 2 &&
            fit.Points.SequenceEqual(copies[..3]) && fit.TangentHandles.SequenceEqual(copies[4..]) &&
            ellipse.Center == copies[3] && ellipse.MajorAxisEnd == copies[0]).IsEqualTo(native.Replaced);
        await Assert.That(ellipse.MinorRadius).IsEqualTo(native.Radius).Within(1e-7);
        await Assert.That(released.Succeeded).IsTrue();
        await Assert.That(released.Ellipses[ellipseIndex].MinorRadius).IsEqualTo(1.25).Within(1e-9);
        for (var index = 0; index < copies.Length; index++)
            await Assert.That(result.Points[copies[index]].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-7);
    }

    /// <summary>Remaps attachments to the surviving curve addresses when an earlier free-form copy is retired.</summary>
    [Test]
    public async Task Should_remap_freeform_curve_addresses_after_retiring_an_instance()
    {
        var request = new SketchSolveRequest2d([new(new(0, 0)), new(new(3, 0)), new(new(0, 4)), new(new(-3, 0))])
        {
            Conics = [new(1, 2, 3, .5)], Ellipses = [new(0, 1, 2)],
            ControlSplines = [new([1, 2, 3], 2)], FitSplines = [new([1, 2, 3])],
        };
        SketchCurveRef2d[] seeds = [new(SketchCurveKind2d.Conic, 0), new(SketchCurveKind2d.Ellipse, 0),
            new(SketchCurveKind2d.ControlSpline, 0), new(SketchCurveKind2d.FitSpline, 0)];
        var placements = SketchPatterns2d.Circular(0, 3, Math.PI);
        var pattern = SketchPattern2d.Create([], seeds, placements.AsSpan());
        var previous = pattern.Instantiate(request);
        var current = pattern.WithPlacements([placements[1]]).Instantiate(request);
        var kept = previous.Instances[1];
        var discarded = previous.Instances[0];
        var active = current.Instances.Single();
        var authored = new SketchSolveRequest2d
        {
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 0, discarded.Curves[0].Copy),
                new(PointCurveConstraintKind.OnCurve, kept.Points[0].Copy, kept.Curves[3].Copy)],
            EllipseRadii = [new(kept.Curves[1].Copy.Index, 2)],
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, kept.Curves[0].Copy, kept.Curves[2].Copy)],
        };
        var remapped = current.RemapConstraintsFrom(previous, authored);
        var operand = remapped.PointCurveConstraints[0];
        var count = remapped.PointCurveConstraints.Length;
        var copiedRadius = remapped.EllipseRadii[0];
        var pair = remapped.CurvePairConstraints[0];
        var result = SketchConstraintSolver.Solve(current.CreateRequest(remapped));

        await Assert.That(active.Id).IsEqualTo(kept.Id);
        await Assert.That(count).IsEqualTo(1);
        await Assert.That(operand.Point).IsEqualTo(active.Points[0].Copy);
        await Assert.That(operand.Curve).IsEqualTo(active.Curves[3].Copy);
        await Assert.That(copiedRadius.Ellipse).IsEqualTo(active.Curves[1].Copy.Index);
        await Assert.That(pair.First).IsEqualTo(active.Curves[0].Copy);
        await Assert.That(pair.Second).IsEqualTo(active.Curves[2].Copy);
        await Assert.That(result.Succeeded).IsTrue();
    }

    [Test]
    public async Task Should_release_copies_with_no_generated_relations()
    {
        var native = NativeCase.Read("released-copies-keep-their-geometry");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 1))];
        var pattern = SketchPattern2d.Create([1], [], SketchPatterns2d.Circular(0, 3, Math.PI).AsSpan());
        var geometry = pattern.Instantiate(new(points));
        var solved = SketchConstraintSolver.Solve(geometry.CreateRequest(new()
        {
            PointConstraints = [new(PointConstraintKind.DistanceX, 0, 1) { Value = 8 }],
        }, retainAssociation: false));

        await Assert.That(solved.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(solved.Points[1].Position.X).IsEqualTo(8d).Within(1e-7);
        await Assert.That(solved.DegreesOfFreedom).IsEqualTo(5);
        for (var index = 0; index < geometry.Instances.Length; index++)
            await Assert.That(solved.Points[geometry.Instances[index].Points.Single().Copy].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-7);
    }

    [Test]
    public async Task Should_leave_an_existing_association_usable_after_a_refused_update()
    {
        var valid = SketchPatterns2d.Circular(0, 3, Math.PI);
        var pattern = SketchPattern2d.Create([1], [], valid.AsSpan());
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 1), true)];
        var before = pattern.Instantiate(new(points));

        await Assert.That(() => pattern.WithPlacements([valid[0], valid[0]])).Throws<ArgumentException>();
        var bad = pattern.WithPlacements([valid[0] with { Center = 9 }]);
        await Assert.That(() => bad.Instantiate(new(points))).Throws<ArgumentOutOfRangeException>();

        var after = pattern.Instantiate(new(points));
        var result = SketchConstraintSolver.Solve(after.CreateRequest());
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(after.Instances.Select(instance => instance.Id).SequenceEqual(before.Instances.Select(instance => instance.Id))).IsTrue();
        await Assert.That(after.Points.SequenceEqual(before.Points)).IsTrue();
    }

    private sealed record NativeCase(string Name, bool Succeeded, double[][] Points, int Count, bool Retained, bool Replaced, double Radius)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "pattern_instances.solidcraft.json");
            using var input = File.OpenRead(path);
            var reference = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
            if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The pattern instance reference must match the SolidCraft pin.");

            return reference.Cases.Single(observation => observation.Name == name);
        }

        internal Point2d PointAt(int index) => new(Points[index][0], Points[index][1]);
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
}
