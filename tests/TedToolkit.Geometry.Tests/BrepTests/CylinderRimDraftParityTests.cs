// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays SolidCore #3639 from solidcore-ops/src/offset/tests.rs and the pinned gallery archive.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class CylinderRimDraftParityTests
{
    private const string SplitArchive = "3639-draft-split-cylinder-past-the-lower-rim.bodies.json.gz";
    private const string SplitHash = "59BB57A7E9E53603FAEB1856F1084E0291349C0EBF4BE6E58CEADF8AC0F34286";
    private const string ExtrudedRecord = "issue_3639_extruded_d_trace.record.json";
    private const string ExtrudedHash = "1701E1FF17FAFB183E0E67D2A06AE5907764600BA23452F6637AFBD9B1FA2F76";

    [Test]
    [Arguments(14.78, 44_113.655_202)]
    [Arguments(14.7826, 44_114.283_430)]
    [Arguments(14.7829, 44_114.355_904)]
    [Arguments(14.79, 44_116.070_287)]
    [Arguments(20d, 45_053.297_035)]
    public async Task Should_close_the_split_cylinder_as_the_drafted_plane_crosses_the_lower_rim(
        double degrees, double expectedVolume)
    {
        var input = ReadInput(SplitArchive, SplitHash, compressed: true);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var before = source.GetVolume(1e-7);
        await Assert.That(before).IsEqualTo(39_183.764_006).Within(.001);
        var result = source.DraftFaces([new(3)], Draft(degrees));

        await CheckSolid(result, expectedVolume);
        await Assert.That(source.GetVolume(1e-7)).IsEqualTo(before);
        if (degrees == 20)
        {
            await Assert.That(result.Faces.Length).IsEqualTo(5);
            // The inclined plane retains y <= 11 + (36 - z) * tan(angle).
            await Assert.That(result.ClassifyPoint(new(0, 19, 1), includeBoundary: false).Region)
                .IsEqualTo(new BrepRegionId(1));
            await Assert.That(result.ClassifyPoint(new(0, 19, 35), includeBoundary: false).Region)
                .IsEqualTo(new BrepRegionId(0));
        }
    }

    [Test]
    [Arguments(14.79, 44_116.070_287, false)]
    [Arguments(14.79, 44_116.070_287, true)]
    [Arguments(20d, 45_053.297_035, false)]
    [Arguments(20d, 45_053.297_035, true)]
    public async Task Should_keep_every_split_wall_face_origin_and_each_neutral_rim_edge(
        double degrees, double expectedVolume, bool jitterRadius)
    {
        var input = ReadInput(SplitArchive, SplitHash, compressed: true);
        if (jitterRadius)
        {
            // The native split-wall regression perturbs only the second wall's analytical radius by two ULPs.
            var secondWall = input.Faces[4];
            if (secondWall.SurfaceLabel is not CylinderSurfaceRecord cylinder)
                throw new InvalidDataException("The saved #3639 split wall has no cylindrical label.");
            var perturbed = cylinder with { Radius = Math.BitIncrement(Math.BitIncrement(cylinder.Radius)) };
            input = input with { Faces = input.Faces.SetItem(4, secondWall with { SurfaceLabel = perturbed }) };
        }
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var edit = BrepOperations.DraftFacesWithHistory(input, [new(3)], SurfaceConverter.ToRecord(Draft(degrees)));
        edit.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(edit.Body, validateTopology: true);

        await CheckSolid(result, expectedVolume);
        edit.History.ValidateCounts(new(result.Faces.Length, result.Edges.Length), [new(input.Faces.Length, input.Edges.Length)]);
        await Assert.That(edit.History.Faces.Length).IsEqualTo(5);
        for (var inputIndex = 0; inputIndex < input.Faces.Length; inputIndex++)
        {
            var origin = BrepHistoryFaceOrigin.Face(0, inputIndex);
            var change = inputIndex == 3 ? BrepHistoryChange.Modified : BrepHistoryChange.Kept;
            await Assert.That(edit.History.Faces.Count(face => face.Change == change &&
                face.Origins.Length == 1 && face.Origins[0] == origin)).IsEqualTo(1);
        }

        // The two arcs meet at the negative-y seam vertex. Interior points distinguish their origins.
        foreach (var witness in new Point3d[] { new(0, 11, 36), new(-12.3, -16.4, 36), new(12.3, -16.4, 36) })
            await CheckRetainedEdge(edit.History, source, result, witness);
        if (!jitterRadius)
        {
            // Check the longitudinal seam and the portions of both lower arcs that were kept by the cut.
            foreach (var witness in new Point3d[] { new(0, -20.5, 18), new(-12.3, -16.4, 0), new(12.3, -16.4, 0) })
                await CheckRetainedEdge(edit.History, source, result, witness);
        }
        await CheckRecordedDraft(edit, result, 3, degrees);
    }

    [Test]
    public async Task Should_keep_the_native_extruded_d_chord_and_arc_origins()
    {
        var input = ReadInput(ExtrudedRecord, ExtrudedHash, compressed: false);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var edit = BrepOperations.DraftFacesWithHistory(input, [new(0)], SurfaceConverter.ToRecord(Draft(20)));
        edit.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(edit.Body, validateTopology: true);

        await CheckSolid(result, 45_053.297_035);
        edit.History.ValidateCounts(new(result.Faces.Length, result.Edges.Length), [new(input.Faces.Length, input.Edges.Length)]);
        await CheckRecordedDraft(edit, result, 0, 20);
        await CheckRetainedEdge(edit.History, source, result, new(0, 11, 36));
        await CheckRetainedEdge(edit.History, source, result, new(12.3, -16.4, 36));
    }

    private static SurfaceDraft Draft(double degrees) =>
        new(new(new(0, 0, 36), new(0, 0, 1)), new(0, 0, 1), degrees * Math.PI / 180);

    private static async Task CheckSolid(Brep result, double expectedVolume)
    {
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(expectedVolume).Within(.001);
    }

    private static async Task CheckRecordedDraft(BrepHistoryResult edit, Brep result, int selected, double degrees)
    {
        var origin = BrepHistoryFaceOrigin.Face(0, selected);
        var output = Enumerable.Range(0, edit.History.Faces.Length).Single(index => edit.History.Faces[index] is
            { Change: BrepHistoryChange.Modified, Origins: [var previous] } && previous == origin);
        await Assert.That(edit.Body.Faces[output].Draft).IsNotNull();
        var definition = result.GetFace(new(output)).DraftedSurface;
        await Assert.That(definition).IsNotNull();
        await Assert.That(definition!.Draft.AngleRadians).IsEqualTo(Draft(degrees).AngleRadians);
    }

    private static async Task CheckRetainedEdge(BrepHistory history, Brep source, Brep result, Point3d point)
    {
        var input = PickInteriorEdge(source, point);
        var output = PickInteriorEdge(result, point);
        var origins = history.Edges[output.Index].Origins;
        await Assert.That(origins.Length).IsEqualTo(1).Because(point.ToString());
        await Assert.That(origins[0]).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, input.Index)).Because(point.ToString());
    }

    private static BrepEdgeId PickInteriorEdge(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
            body.ClosestPointOnEdge(id, point, 1e-8) is { Distance: < 1e-8, EdgeParameter: { } parameter } &&
            body.GetEdge(id).Interval is var interval && interval.Min < parameter && parameter < interval.Max);

    private static BrepRecord ReadInput(string name, string hash, bool compressed)
    {
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException($"The saved #3639 fixture {name} differs from the pin.");
        input.Position = 0;
        using var gzip = compressed ? new GZipStream(input, CompressionMode.Decompress, leaveOpen: true) : null;
        using var document = JsonDocument.Parse(gzip is null ? input : gzip);
        return BrepConverter.FromSolidCoreRecord(compressed ? document.RootElement.GetProperty("b1") : document.RootElement);
    }
}
