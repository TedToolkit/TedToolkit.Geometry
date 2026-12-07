using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepPrimitivesTests;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    /// <summary>Compares signed moves of a plane, adjacent planes, and all planes with the pinned operation.</summary>
    [Test]
    [Arguments("box-top-out", 1.5, 1)]
    [Arguments("box-top-in", -1.5, 1)]
    [Arguments("box-top-right", 1d, 2)]
    [Arguments("box-all", -1d, 6)]
    [Arguments("box-tiny", 1e-7, 1)]
    public async Task Should_offset_only_the_selected_box_supports(string scenario, double distance, int selectedCount)
    {
        var body = Box();
        var selected = selectedCount == 6 ? Enumerable.Range(0, 6).Select(i => new BrepFaceId(i)).ToArray()
            : new BrepFaceId[] { new(1), new(3) };
        var result = await Compare(body, selected.AsMemory(0, selectedCount), distance, scenario);
        if (scenario == "box-tiny")
            await Assert.That(result.Vertices.ToArray().Max(vertex => vertex.Point.Z)).IsEqualTo(4 + distance).Within(1e-11);
    }

    /// <summary>Checks that a moved oblique plane retains its normal distance from the source support.</summary>
    [Test]
    public async Task Should_extend_the_fixed_sides_to_an_oblique_plane()
    {
        Point3d a = new(0, 0, 0), b = new(8, 0, 0), c = new(0, 6, 0);
        var body = BrepPrimitives.CreateLinearSweep(
            [new LineSegment3d(a, b).ToBSplineCurve(), new LineSegment3d(b, c).ToBSplineCurve(),
                new LineSegment3d(c, a).ToBSplineCurve()], new(0, 0, 1), 4);
        var side = FindFace(body, point => Math.Abs(3 * point.X + 4 * point.Y - 24) < 1e-9);
        var moved = body.OffsetFaces([side], 1);
        await Assert.That(moved.GetVolume(1e-8)).IsEqualTo(96 * Math.Pow(29d / 24, 2)).Within(1e-7);
        await Assert.That(moved.Vertices.ToArray().Max(vertex => 3 * vertex.Point.X + 4 * vertex.Point.Y))
            .IsEqualTo(29d).Within(1e-9);
    }

    /// <summary>Compares a moved conic wall or cap, including both rebuilt circular rims.</summary>
    [Test]
    [Arguments("frustum-top-out", false, 2, 1d)]
    [Arguments("frustum-wall-in", false, 0, -.5)]
    [Arguments("cylinder-wall-out", true, 0, 1d)]
    public async Task Should_remate_a_displaced_conic_face(string scenario, bool cylinder, int face, double distance)
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 5, cylinder ? 5 : 3, 10);
        var result = await Compare(body, new[] { new BrepFaceId(face) }, distance, scenario);
        foreach (var edge in result.Edges.ToArray().Where(edge => edge.StartVertex == edge.EndVertex))
        {
            var reference = edge.Curve.Evaluate(edge.Interval.Min);
            var point = edge.Curve.Evaluate(edge.Interval.Evaluate(.36));
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(double.Hypot(reference.X, reference.Y)).Within(1e-9);
            await Assert.That(point.Z).IsEqualTo(reference.Z).Within(1e-9);
        }
    }

    /// <summary>Checks that moving either step top onto the other removes the wall and joins the faces.</summary>
    [Test]
    [Arguments("step-close-up-kernel", 10d, 10d)]
    [Arguments("step-close-up", 10d, 10d)]
    [Arguments("step-close-down", 20d, -10d)]
    public async Task Should_close_and_merge_the_step(string scenario, double height, double distance)
    {
        var body = Step();
        var row = FindFace(body, p => Math.Abs(p.Z - height) < 1e-9);
        var result = await Compare(body, new[] { row }, distance, scenario);
        await Assert.That(result.Faces.Length).IsEqualTo(6);
    }

    /// <summary>Checks that a partial step move trims its stationary riser.</summary>
    [Test]
    public async Task Should_trim_the_step_wall_on_its_existing_support()
    {
        var body = Step();
        var low = FindFace(body, p => Math.Abs(p.Z - 10) < 1e-9);
        var moved = await Compare(body, new[] { low }, 4, "step-partial-up");
        var wall = FindFace(moved, p => Math.Abs(p.X - 20) < 1e-9);
        var bounds = moved.GetFaceBounds(wall, modelTolerance: 0);
        await Assert.That(bounds.Min.Z).IsEqualTo(14d).Within(1e-9);
        await Assert.That(bounds.Max.Z).IsEqualTo(20d).Within(1e-9);
    }

    /// <summary>Checks refused moves, including clearance and selection errors, against the pinned status.</summary>
    [Test]
    public async Task Should_refuse_an_invalid_selection_or_consumed_solid()
    {
        var body = Box();
        var native = await Native();
        await Assert.That(native["box-no-room"][1]).IsEqualTo(1d);
        await Assert.That(() => body.OffsetFaces([new(1)], -4.5)).Throws<InvalidOperationException>();
        await Assert.That(native["box-duplicate"][1]).IsEqualTo(3d);
        await Assert.That(() => body.OffsetFaces([new(1), new(1)], 1)).Throws<ArgumentException>();
        await Assert.That(native["box-empty-selection"][1]).IsEqualTo(3d);
        await Assert.That(() => body.OffsetFaces([], 1)).Throws<ArgumentException>();
        await Assert.That(() => body.OffsetFaces([new(6)], 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.OffsetFaces([new(1)], 0)).Throws<ArgumentOutOfRangeException>();
        using var canceled = new CancellationTokenSource();
        canceled.Cancel();
        await Assert.That(() => body.OffsetFaces([new(1)], 1, cancellationToken: canceled.Token)).Throws<OperationCanceledException>();
    }

    /// <summary>Checks that the same straight rolling radius follows either or both of its planar supports.</summary>
    [Test]
    [Arguments("top-out", 1d, 2d, false, false)]
    [Arguments("top-in", -1d, 2d, false, false)]
    [Arguments("side-out", 2d, 3d, true, false)]
    [Arguments("top-and-side", 1d, 2d, false, true)]
    public async Task Should_keep_the_radius_of_a_followed_linear_round(string scenario, double distance, double radius,
        bool vertical, bool both)
    {
        var (body, selected) = RoundedBox(vertical, both, radius);
        var moved = await Compare(body, selected, distance, (await NativeRounds())[scenario]);
        var round = moved.Faces.ToArray().Select(face => face.Surface.RecognizeAnalyticSupport(0))
            .OfType<CylinderSurface3d>().Single();
        await Assert.That(round.Radius).IsEqualTo(radius).Within(1e-9);
    }

    /// <summary>Checks that two independent rounds follow their respective edges in one immutable edit.</summary>
    [Test]
    public async Task Should_rebuild_independent_rounds_as_one_group()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 60, 40, 20);
        BrepEdgeRound[] rounds = [new(EdgeAt(box, new(30, 0, 20)), 2), new(EdgeAt(box, new(30, 40, 20)), 3)];
        await Assert.That(ExactRoundBuilder.TryRoundEdges(box, rounds, out var body)).IsTrue();
        var top = FindFace(body!, point => Math.Abs(point.Z - 20) < 1e-9);
        var traced = BrepOperations.OffsetFacesWithHistory(BrepConverter.ToRecord(body!), [top], 1);
        var moved = BrepConverter.ToKernel(traced.Body);
        await Assert.That(moved.GetVolume(1e-8)).IsEqualTo(60 * (40 * 21 - 13 * (1 - Math.PI / 4))).Within(1e-5);
        var radii = moved.Faces.ToArray().Select(face => face.Surface.RecognizeAnalyticSupport(0))
            .OfType<CylinderSurface3d>().Select(cylinder => cylinder.Radius).Order().ToArray();
        await Assert.That(radii.Length).IsEqualTo(2);
        await Assert.That(radii[0]).IsEqualTo(2d).Within(1e-9);
        await Assert.That(radii[1]).IsEqualTo(3d).Within(1e-9);
        for (var i = 0; i < moved.Faces.Length; i++)
        {
            if (moved.Faces[i].Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d round)
                continue;
            var original = traced.History.Faces[i].Origins.Single();
            await Assert.That(body!.Faces[original.Index].Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d from &&
                Math.Abs(from.Radius - round.Radius) < 1e-9).IsTrue();
            await Assert.That(traced.History.Faces[i].Change).IsEqualTo(BrepHistoryChange.Kept);
        }
    }

    /// <summary>Checks that a boss foot keeps its circular section while its cylindrical wall moves.</summary>
    [Test]
    [Arguments("boss-out", 1d)]
    [Arguments("boss-in", -1d)]
    [Arguments("boss-in-deeper", -3d)]
    public async Task Should_rebuild_a_concave_foot_round_on_the_moved_cylinder(string scenario, double distance)
    {
        var file = Path.Combine(AppContext.BaseDirectory, "Reference", "wr605-boss-source.stp");
        var body = BrepConverter.ToKernel(RingFilletRemovalTests.ReadSolid(await File.ReadAllTextAsync(file)));
        var wall = Array.FindIndex(body.Faces.ToArray(), face => face.Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d);
        await Assert.That(wall).IsGreaterThanOrEqualTo(0);
        var moved = await Compare(body, new[] { new BrepFaceId(wall) }, distance, (await NativeRounds())[scenario]);
        var supports = moved.Faces.ToArray().Select(face => face.Surface.RecognizeAnalyticSupport(0)).ToArray();
        await Assert.That(supports.OfType<CylinderSurface3d>().Single().Radius).IsEqualTo(10 + distance).Within(1e-8);
        await Assert.That(supports.OfType<TorusSurface3d>().Single().MinorRadius).IsEqualTo(2d).Within(1e-8);
    }

    /// <summary>Refuses an inward move that leaves no room behind its rounded side.</summary>
    [Test]
    public async Task Should_refuse_when_the_offset_consumes_a_rounded_solid()
    {
        var (body, selection) = RoundedBox(vertical: false, both: false, radius: 2);
        await Assert.That((await NativeRounds())["no-room"][0]).IsEqualTo(0d);
        await Assert.That(() => body.OffsetFaces(selection, -25)).Throws<InvalidOperationException>();
        await Assert.That(() => BrepOperations.OffsetFacesWithHistory(BrepConverter.ToRecord(body), selection, -25))
            .Throws<InvalidOperationException>();
    }

    private static (Brep Body, BrepFaceId[] Selection) RoundedBox(bool vertical, bool both, double radius)
    {
        var box = vertical ? BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20)
            : BrepPrimitives.CreateBox(Frame3d.Identity, 60, 40, 20);
        var edge = EdgeAt(box, vertical ? new(40, 0, 10) : new(30, 0, 20));
        if (!ExactRoundBuilder.TryRoundEdges(box, [edge], radius, out var body))
            throw new InvalidOperationException("The test solid's round did not fit.");
        var side = FindFace(body, vertical ? point => Math.Abs(point.X - 40) < 1e-9 : point => Math.Abs(point.Z - 20) < 1e-9);
        return (body, both ? [side, FindFace(body, point => Math.Abs(point.Y) < 1e-9)] : [side]);
    }

    private static BrepEdgeId EdgeAt(Brep body, Point3d center) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(center).Length < 1e-9;
        });

    private static async Task<Brep> Compare(Brep body, ReadOnlyMemory<BrepFaceId> selected, double distance, string scenario) =>
        await Compare(body, selected, distance, (await Native())[scenario]);

    private static async Task<Brep> Compare(Brep body, ReadOnlyMemory<BrepFaceId> selected, double distance, double[] expected,
        double[]? expectedHistory = null)
    {
        var record = BrepConverter.ToRecord(body);
        var serialized = JsonSerializer.Serialize(record);
        BrepRecord result;
        if (expectedHistory is null)
        {
            result = BrepOperations.OffsetFaces(record, selected.Span, distance);
        }
        else
        {
            var traced = BrepOperations.OffsetFacesWithHistory(record, selected.Span, distance);
            await CheckPartitionHistory(body, traced, selected.ToArray(), expectedHistory);
            result = traced.Body;
        }
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(serialized);
        var moved = BrepConverter.ToKernel(exchanged);
        await Assert.That(moved.IsManifoldSolid).IsTrue();
        await Assert.That(moved.Faces.Length).IsEqualTo((int)expected[1]);
        await Assert.That(moved.Edges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(moved.Vertices.Length).IsEqualTo((int)expected[3]);
        var openEdges = Enumerable.Range(0, moved.Edges.Length).Count(i => moved.GetRadialEdgeUses(new(i)).Length == 1);
        await Assert.That(openEdges).IsEqualTo((int)expected[4]);
        await Assert.That(moved.GetVolume(1e-8)).IsEqualTo(expected[5]).Within(1e-5);
        await Assert.That(moved.GetSurfaceArea(1e-8)).IsEqualTo(expected[6]).Within(1e-5);
        var vertices = moved.Vertices.ToArray();
        for (var i = 7; i < expected.Length; i += 3)
        {
            var point = new Point3d(expected[i], expected[i + 1], expected[i + 2]);
            await Assert.That(vertices.Min(vertex => vertex.Point.OffsetFrom(point).Length)).IsLessThan(1e-6);
        }
        return moved;
    }

    private static BrepFaceId FindFace(Brep body, Func<Point3d, bool> onSupport) =>
        Enumerable.Range(0, body.Faces.Length).Select(index => new BrepFaceId(index)).Single(face =>
            body.GetFace(face).Loops.ToArray().All(loop => body.GetLoop(loop).Edges.ToArray().All(use =>
                onSupport(body.GetVertex(body.GetEdge(use.Edge).StartVertex!.Value).Point) &&
                onSupport(body.GetVertex(body.GetEdge(use.Edge).EndVertex!.Value).Point))));

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 8, 6, 4);

    private static Brep Step() => Brep.Boolean(BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20),
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(20, -1, 10)), 21, 32, 11), BrepBooleanOperation.Difference);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("selected_face_offsets", "TEDTOOLKIT_SELECTED_FACE_OFFSETS_REFERENCE");

    private static Task<IReadOnlyDictionary<string, double[]>> NativeRounds() =>
        SolidCoreReference.ReadObservations("followed_face_rounds", "TEDTOOLKIT_FOLLOWED_FACE_ROUNDS_REFERENCE");
}
