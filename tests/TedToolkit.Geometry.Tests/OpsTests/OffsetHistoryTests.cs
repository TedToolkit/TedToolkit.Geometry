using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OffsetHistoryTests
{
    [Test]
    [Arguments("history-square", false)]
    [Arguments("history-symmetric-square", true)]
    [Arguments("history-split-plane", false)]
    public async Task Should_capture_thickened_caps_walls_and_joined_edge_origins(string key, bool symmetric)
    {
        var sheet = key == "history-split-plane" ? ThickenSheetTests.CreateSplitPlane()
            : BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 10, 10));
        var operand = BrepConverter.ToRecordWithRadialUses(sheet);
        var saved = JsonSerializer.Serialize(operand);
        var result = BrepOperations.ThickenSheetWithHistory(operand, 1, symmetric);
        await Compare(key, operand, result);
        await Assert.That(JsonSerializer.Serialize(operand)).IsEqualTo(saved);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.ThickenSheet(operand, 1, symmetric)));

        var history = result.History;
        for (var i = 0; i < history.Faces.Length; i++)
        {
            var face = history.Faces[i];
            if (face.Origins is [{ Kind: BrepHistoryFaceOriginKind.Edge } wall])
            {
                var boundaryEdges = result.Body.Faces[i].Loops.SelectMany(loop => result.Body.Loops[loop].Trims)
                    .Where(trim => trim.Edge is not null).Select(trim => history.Edges[trim.Edge!.Value]);
                var railOrigins = boundaryEdges.SelectMany(edge => edge.Origins).OfType<BrepHistoryEdgeOrigin.Edge>()
                    .Select(edge => edge.EdgeIndex).Distinct().ToArray();
                await Assert.That(railOrigins.SequenceEqual([wall.Index])).IsTrue();
            }
        }
        if (key == "history-split-plane")
        {
            await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Generated && face.Origins.IsEmpty)).IsEqualTo(1);
            await Assert.That(history.Edges.Count(edge => edge.Origins.Length == 2)).IsEqualTo(2);
        }
    }

    [Test]
    public async Task Should_capture_local_face_movement_and_original_boundary_intersections()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var operand = BrepConverter.ToRecordWithRadialUses(source);
        var top = Enumerable.Range(0, operand.Faces.Length).Single(i => SideFaces(operand, i).All(v => v.Z == 10));
        var result = BrepOperations.OffsetFacesWithHistory(operand, [new(top)], 2);
        await Compare("history-local-box", operand, result);
        var transformed = result.History.Faces.Single(face => face.Change == BrepHistoryChange.Modified);
        await Assert.That(transformed.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, top));
        await VerifyEdgeSources(operand, result.History);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.OffsetFaces(operand, [new(top)], 2)));
    }

    [Test]
    [Arguments("history-shell-box-open", -1, true)]
    [Arguments("history-shell-box-closed", -1, false)]
    [Arguments("history-shell-box-outward", 1, true)]
    public async Task Should_follow_box_shell_copies_and_opening_rims(string key, double thickness, bool open)
    {
        var operand = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        var saved = JsonSerializer.Serialize(operand);
        var top = Enumerable.Range(0, operand.Faces.Length).Single(i => SideFaces(operand, i).All(v => v.Z == 10));
        BrepFaceId[] opening = open ? [new(top)] : [];
        var result = BrepOperations.ShellWithHistory(operand, thickness, opening);
        await Compare(key, operand, result);
        await Assert.That(JsonSerializer.Serialize(operand)).IsEqualTo(saved);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(operand, thickness, opening)));

        var history = result.History;
        if (open)
        {
            var rim = Enumerable.Range(0, result.Body.Faces.Length).Single(i => result.Body.Faces[i].Loops.Length == 2);
            var origin = thickness > 0 ? BrepHistoryFaceOrigin.Offset(0, top) : BrepHistoryFaceOrigin.Face(0, top);
            await Assert.That(history.Faces[rim].Origins.Single()).IsEqualTo(origin);
            await Assert.That(SideFaces(result.Body, rim).All(point => point.Z == 10)).IsTrue();
        }

        await VerifyEdgeSources(operand, history);
    }

    [Test]
    [Arguments("history-shell-sphere-inward", -1)]
    [Arguments("history-shell-sphere-outward", 1)]
    public async Task Should_follow_sphere_shell_copies_and_each_seam(string key, double thickness)
    {
        var operand = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSphere(Frame3d.Identity, 5));
        var result = BrepOperations.ShellWithHistory(operand, thickness);
        await Compare(key, operand, result, volumeTolerance: 1e-5);
        await VerifyEdgeSources(operand, result.History);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(operand, thickness)));
        for (var i = 0; i < result.Body.Faces.Length; i++)
        {
            var origin = result.History.Faces[i].Origins.Single();
            var expectedRadius = origin.Kind == BrepHistoryFaceOriginKind.Offset ? 5 + thickness : 5;
            var vertices = SideFaces(result.Body, i);
            await Assert.That(vertices.All(point => Math.Abs(double.Hypot(double.Hypot(point.X, point.Y), point.Z) - expectedRadius) < 1e-8)).IsTrue();
        }
    }

    [Test]
    [Arguments("cylinder-inward", -1d, "closed")]
    [Arguments("cylinder-outward", 1d, "closed")]
    [Arguments("cylinder-top-inward", -1d, "top")]
    [Arguments("cylinder-top-outward", 1d, "top")]
    [Arguments("cylinder-both-inward", -1d, "both")]
    [Arguments("cylinder-both-outward", 1d, "both")]
    [Arguments("cylinder-side-inward", -1d, "side")]
    [Arguments("cylinder-side-outward", 1d, "side")]
    [Arguments("frustum-top-inward", -1d, "top")]
    [Arguments("frustum-top-outward", 1d, "top")]
    [Arguments("frustum-closed-inward", -1d, "closed")]
    [Arguments("frustum-both-outward", 1d, "both")]
    public async Task Should_track_capped_conic_shell_faces_rims_and_seams(string key, double thickness, string opening)
    {
        var cylinder = key.StartsWith("cylinder", StringComparison.Ordinal);
        var operand = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(Frame3d.Identity, 5, cylinder ? 5 : 3, 10));
        BrepFaceId[] openings = opening switch
        {
            "top" => [new(2)],
            "both" => [new(1), new(2)],
            "side" => [new(0)],
            _ => [],
        };
        var native = cylinder ? await SolidCoreReference.ReadObservations("round_solid_shell", "TEDTOOLKIT_ROUND_SOLID_SHELL_REFERENCE")
            : await SolidCoreReference.ReadObservations("capped_analytic_shell", "TEDTOOLKIT_CAPPED_ANALYTIC_SHELL_REFERENCE");
        var result = BrepOperations.ShellWithHistory(operand, thickness, openings);
        await Compare(key, operand, result, volumeTolerance: 1e-4, expected: native[$"history-{key}"]);
        await VerifyEdgeSources(operand, result.History);
        await Assert.That(JsonSerializer.Serialize(result.Body))
            .IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(operand, thickness, openings)));
    }

    [Test]
    [Arguments("dome-open-inward", -2d, 0d, 1)]
    [Arguments("dome-open-outward", 2d, 0d, 1)]
    [Arguments("dome-closed-inward", -2d, 0d, 0)]
    [Arguments("dome-closed-outward", 2d, 0d, 0)]
    [Arguments("high-cap-open-inward", -2d, 8d, 1)]
    [Arguments("dome-flat-wall", -2d, 0d, 2)]
    public async Task Should_track_spherical_cap_shell_faces_rims_and_seams(string key, double thickness, double level, int open)
    {
        var source = BrepPrimitives.CreateSphericalCapCell(Frame3d.Identity, 20, level, Brep.DefaultTolerance);
        var operand = BrepConverter.ToRecordWithRadialUses(source);
        BrepFaceId[] openings = open == 0 ? [] : [new(2 - open)];
        var native = await SolidCoreReference.ReadObservations("capped_analytic_shell", "TEDTOOLKIT_CAPPED_ANALYTIC_SHELL_REFERENCE");
        var result = BrepOperations.ShellWithHistory(operand, thickness, openings);
        await Compare(key, operand, result, volumeTolerance: 1e-4, expected: native[$"history-{key}"]);
        await VerifyEdgeSources(operand, result.History);
        await Assert.That(JsonSerializer.Serialize(result.Body))
            .IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(operand, thickness, openings)));
    }

    [Test]
    [Arguments("history-local-frustum-cap", 3d, false, 1d)]
    [Arguments("history-local-frustum-wall", 3d, true, -.5d)]
    [Arguments("history-local-cylinder-wall", 5d, true, 1d)]
    public async Task Should_follow_conic_supports_rims_and_seam_after_a_local_move(string key, double topRadius, bool wall, double distance)
    {
        var operand = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(Frame3d.Identity, 5, topRadius, 10));
        var selected = Enumerable.Range(0, operand.Faces.Length).Single(i => wall
            ? SideFaces(operand, i).Select(point => point.Z).Distinct().Count() > 1
            : SideFaces(operand, i).All(point => point.Z == 10));
        var result = BrepOperations.OffsetFacesWithHistory(operand, [new(selected)], distance);
        await Compare(key, operand, result, volumeTolerance: 1e-5);
        await Assert.That(result.History.Faces.Single(face => face.Change == BrepHistoryChange.Modified).Origins.Single())
            .IsEqualTo(BrepHistoryFaceOrigin.Face(0, selected));
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.OffsetFaces(operand, [new(selected)], distance)));
        await VerifyEdgeSources(operand, result.History);
    }

    [Test]
    public async Task Should_report_cancellation_without_publishing_partial_history()
    {
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var body = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        await Assert.That(() => BrepOperations.ThickenSheetWithHistory(sheet, 1, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(() => BrepOperations.OffsetFacesWithHistory(body, [new(0)], 2, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(() => BrepOperations.ShellWithHistory(body, -1, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static IEnumerable<Coordinate3> SideFaces(BrepRecord record, int face) => record.Faces[face].Loops
        .SelectMany(loop => record.Loops[loop].Trims).Where(trim => trim.Edge.HasValue)
        .Select(trim => record.Vertices[record.Edges[trim.Edge!.Value].StartVertex!.Value].Point);

    private static async Task VerifyEdgeSources(BrepRecord operand, BrepHistory history)
    {
        foreach (var edge in history.Edges)
        {
            var origin = (BrepHistoryEdgeOrigin.Edge)edge.Origins.Single();
            var sides = edge.Faces.Select(i => history.Faces[i].Origins.Single().Index).Order();
            var sourceSides = operand.Edges[origin.EdgeIndex].Uses!.Value.Select(use => use.Face).Distinct().Order();
            await Assert.That(sides.SequenceEqual(sourceSides)).IsTrue();
        }
    }

    private static async Task Compare(string key, BrepRecord operand, BrepHistoryResult result, double volumeTolerance = 1e-7,
        double[]? expected = null)
    {
        expected ??= (await SolidCoreReference.ReadObservations("sheet_thicken", "TEDTOOLKIT_SHEET_THICKEN_REFERENCE"))[key];
        var history = result.History;
        history.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(operand.Faces.Length, operand.Edges.Length)]);
        var faceOrigins = history.Faces.SelectMany(face => face.Origins).ToArray();
        var edges = new int[operand.Edges.Length];
        foreach (var edge in history.Edges.SelectMany(edge => edge.Origins).OfType<BrepHistoryEdgeOrigin.Edge>())
            edges[edge.EdgeIndex]++;
        Array.Sort(edges);

        double[] counts = [history.Faces.Length, history.Edges.Length,
            history.Faces.Count(face => face.Change == BrepHistoryChange.Kept), history.Faces.Count(face => face.Change == BrepHistoryChange.Modified),
            faceOrigins.Count(origin => origin.Kind == BrepHistoryFaceOriginKind.Offset), faceOrigins.Count(origin => origin.Kind == BrepHistoryFaceOriginKind.Edge),
            history.Faces.Count(face => face.Change == BrepHistoryChange.Generated && face.Origins.IsEmpty), history.Edges.Count(edge => edge.Origins.IsEmpty),
            ..edges.Select(count => (double)count)];
        // Native cleanup carries one segment's edge tag on each joined rail. The managed join carries both.
        double[] difference = key == "history-split-plane" ? [0, 0, 0, 0, 0, -1, 1, 0, 2, 0, 0, 0, 0] : new double[counts.Length];
        await Assert.That(counts.Zip(expected[1..], (managed, rust) => managed - rust).SequenceEqual(difference)).IsTrue()
            .Because($"{key} expected [{string.Join(", ", expected[1..])}], observed [{string.Join(", ", counts)}]");
        await Assert.That(BrepOperations.Measure(result.Body, 1e-8).Volume).IsEqualTo(expected[0]).Within(volumeTolerance);
    }
}
