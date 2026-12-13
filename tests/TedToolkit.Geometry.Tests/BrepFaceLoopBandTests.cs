using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceLoopBandTests
{
    [Test]
    [Arguments("band")]
    [Arguments("reordered")]
    [Arguments("reversed")]
    [Arguments("same-winding")]
    [Arguments("two-bands")]
    [Arguments("unpaired")]
    [Arguments("same-station")]
    [Arguments("swapped")]
    [Arguments("band-hole")]
    [Arguments("lower-pole")]
    [Arguments("upper-pole")]
    [Arguments("lower-pole-point")]
    [Arguments("upper-pole-point")]
    [Arguments("segmented-rims")]
    [Arguments("winding-rims")]
    public Task Should_match_native_winding_boundaries_on_a_face_with_a_missing_seam(string key) =>
        CompareFixture("face_loop_bands", "TEDTOOLKIT_FACE_LOOP_BANDS_REFERENCE", key,
            key == "swapped" ? SurfaceParameterAxis.V : SurfaceParameterAxis.U);

    [Test]
    [Arguments("u-band", SurfaceParameterAxis.U)]
    [Arguments("u-wrap", SurfaceParameterAxis.U)]
    [Arguments("u-reordered", SurfaceParameterAxis.U)]
    [Arguments("u-all-forward", SurfaceParameterAxis.U)]
    [Arguments("u-all-backward", SurfaceParameterAxis.U)]
    [Arguments("u-single-forward", SurfaceParameterAxis.U)]
    [Arguments("u-single-backward", SurfaceParameterAxis.U)]
    [Arguments("u-many", SurfaceParameterAxis.U)]
    [Arguments("u-conflicting-entries", SurfaceParameterAxis.U)]
    [Arguments("u-backtracking", SurfaceParameterAxis.U)]
    [Arguments("v-band", SurfaceParameterAxis.V)]
    [Arguments("v-wrap", SurfaceParameterAxis.V)]
    [Arguments("v-reordered", SurfaceParameterAxis.V)]
    [Arguments("mixed-winding", SurfaceParameterAxis.U)]
    [Arguments("seam-boundary", SurfaceParameterAxis.U)]
    [Arguments("coincident-seam", SurfaceParameterAxis.U)]
    [Arguments("u-swap", SurfaceParameterAxis.V)]
    public Task Should_match_the_cyclic_winding_pairs_on_a_torus(string key, SurfaceParameterAxis axis) =>
        CompareFixture("face_loop_torus", "TEDTOOLKIT_FACE_LOOP_TORUS_REFERENCE", key, axis);

    [Test]
    [Arguments("u-band-hole")]
    [Arguments("u-wrap-hole-low")]
    [Arguments("u-wrap-hole-high")]
    public Task Should_match_native_refusal_when_the_hole_bisector_has_no_entering_winding_contact(string key) =>
        CompareFixture("face_loop_torus", "TEDTOOLKIT_FACE_LOOP_TORUS_REFERENCE", key, SurfaceParameterAxis.U);

    /// <summary>Checks the pinned acceptance when the same hole begins at its next trim.</summary>
    [Test]
    [Arguments("u-band-hole", 0)]
    [Arguments("u-wrap-hole-low", 1)]
    [Arguments("u-wrap-hole-high", 1)]
    public async Task Should_match_native_containment_when_the_next_trim_selects_the_transverse_bisector(string key, int lower)
    {
        var (source, _) = await SolidCoreReference.ReadRecord("face_loop_torus", "TEDTOOLKIT_FACE_LOOP_TORUS_REFERENCE", $"{key}-record");
        var record = SolidCoreBrepReference.Read(source);
        var hole = record.Faces[0].Loops[^1];
        var original = record.Loops[hole].Trims;
        var trims = original.ToBuilder();
        var edges = record.Edges.ToBuilder();
        var vertices = record.Vertices.ToBuilder();
        var firstEdge = original[0].Edge!.Value;
        var firstVertex = record.Edges[firstEdge].StartVertex!.Value;
        // Move the start one trim forward and keep the first encounter order of edges and vertices.
        for (var i = 0; i < original.Length; i++)
        {
            var trim = original[(i + 1) % original.Length];
            var edge = record.Edges[trim.Edge!.Value];
            var use = edge.Uses!.Value[0] with { TrimIndex = i };
            vertices[firstVertex + i] = record.Vertices[edge.StartVertex!.Value];
            edges[firstEdge + i] = edge with
            {
                StartVertex = firstVertex + i,
                EndVertex = firstVertex + (i + 1) % original.Length,
                Uses = [use],
            };
            trims[i] = trim with { Edge = firstEdge + i };
        }
        var rotated = record with
        {
            Vertices = vertices.MoveToImmutable(),
            Edges = edges.MoveToImmutable(),
            Loops = record.Loops.SetItem(hole, new(trims.MoveToImmutable())),
        };
        var body = BrepConverter.ToKernel(rotated);
        await Assert.That(body.TryClassifyFaceLoops(new(0), out var actual)).IsTrue();
        await Assert.That(actual.Length).IsEqualTo(3);
        await Assert.That(actual[lower].Role).IsEqualTo(BrepFaceLoopRole.PeriodicLower);
        await Assert.That(actual[1 - lower].Role).IsEqualTo(BrepFaceLoopRole.PeriodicUpper);
        await Assert.That(actual[2].Role).IsEqualTo(BrepFaceLoopRole.Inner);
    }

    private static async Task CompareFixture(string fixture, string reference, string key, SurfaceParameterAxis axis)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(fixture, reference, $"{key}-record");
        var record = SolidCoreBrepReference.Read(source);
        var body = ReadBody(record, key);
        var expected = observations[key];
        var success = body.TryClassifyFaceLoops(new(0), out var actual);
        await Assert.That(success).IsEqualTo(expected[0] == 1).Because(key);
        if (!success)
        {
            await Assert.That(actual).IsEmpty();
            return;
        }

        await Compare(actual, expected, axis);
        var reopened = ReadBody(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!, key);
        await Assert.That(reopened.TryClassifyFaceLoops(new(0), out var restored)).IsTrue();
        await Assert.That(restored.SequenceEqual(actual)).IsTrue();
        var count = body.GetFace(new(0)).Loops.Length;
        await Assert.That(count).IsEqualTo(actual.Length);
        if (key == "winding-rims")
        {
            var lower = body.GetLoop(actual[0].Loop).GetTrim(0).ParameterCurve;
            var upperLoop = body.GetLoop(actual[1].Loop);
            var upper = upperLoop.GetTrim(upperLoop.TrimCount - 1).ParameterCurve;
            await Assert.That(lower.Evaluate(lower.DomainEnd).Y).IsGreaterThan(upper.Evaluate(upper.DomainStart).Y);
            await Assert.That(upper.Evaluate((upper.DomainStart + upper.DomainEnd) / 2).Y -
                lower.Evaluate((lower.DomainStart + lower.DomainEnd) / 2).Y).IsEqualTo(2d).Within(1e-12);
        }
    }

    private static Brep ReadBody(BrepRecord record, string key)
    {
        var body = BrepConverter.ToKernel(record);
        return key is "swapped" or "u-swap" ? BrepStitcher.FlipFaces(body, [new(0)]) : body;
    }

    private static async Task Compare(BrepFaceLoopClassification[] actual, double[] native, SurfaceParameterAxis axis)
    {
        await Assert.That(actual.Length).IsEqualTo((native.Length - 1) / 4);
        for (var i = 0; i < actual.Length; i++)
        {
            var start = 1 + i * 4;
            var item = actual[i];
            var role = native[start] switch
            {
                0 => BrepFaceLoopRole.Point,
                2 => BrepFaceLoopRole.Inner,
                5 => BrepFaceLoopRole.PeriodicLower,
                6 => BrepFaceLoopRole.PeriodicUpper,
                _ => throw new InvalidOperationException("Unexpected native containment role."),
            };
            var orientation = native[start + 1] switch
            {
                1 => BrepLoopOrientation.Counterclockwise,
                -1 => BrepLoopOrientation.Clockwise,
                _ => BrepLoopOrientation.Undetermined,
            };
            await Assert.That(item.Loop.Index).IsEqualTo(i);
            await Assert.That(item.Role).IsEqualTo(role);
            await Assert.That(item.Orientation).IsEqualTo(orientation);
            await Assert.That(item.WindingAxis).IsEqualTo(role is BrepFaceLoopRole.PeriodicLower or BrepFaceLoopRole.PeriodicUpper
                ? axis : (SurfaceParameterAxis?)null);
            await Assert.That(item.Parent?.Index ?? -1).IsEqualTo((int)native[start + 2]);
            var partner = (int)native[start + 3];
            await Assert.That(item.PeriodicPartner?.Index ?? -1).IsEqualTo(partner);
            if (partner >= 0)
                await Assert.That(actual[partner].PeriodicPartner).IsEqualTo(item.Loop);
        }
    }
}
