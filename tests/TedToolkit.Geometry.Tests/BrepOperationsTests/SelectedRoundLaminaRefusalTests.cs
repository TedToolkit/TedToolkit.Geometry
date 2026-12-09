// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Combines blend_edgeuse_unless with the pinned face-boundary-lamina-holed-sheet observation.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedRoundLaminaRefusalTests
{
    /// <summary>Names the original lamina edge on the pinned holed sheet without publishing a rounded body.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_report_not_two_faces_for_a_single_face_owned_edge(bool explicitRadial)
    {
        var snapshot = TrimmedFaceSilhouetteTests.HoledBowl();
        var native = (await CurvatureSampleReference.Read())["face-boundary-lamina-holed-sheet"];
        var lamina = Enumerable.Range(0, snapshot.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(snapshot.IsLaminaEdge).ToArray();
        await Assert.That(lamina.Length).IsEqualTo((int)native[6]);
        var edge = lamina[^1];
        var input = BrepConverter.ToRecordWithRadialUses(snapshot);
        if (!explicitRadial)
            input = input with { Edges = [.. input.Edges.Select(item => item with { Uses = null })] };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(input.Edges[edge.Index].Uses?.Length).IsEqualTo(explicitRadial ? 1 : (int?)null);
        var before = JsonSerializer.Serialize(input);
        BrepEdgeRound[] rounds = [new(edge, .1)];

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds, out var result, out var faces, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        var detail = refusal as BrepSelectedRoundRefusal.NotBlendable ??
            throw new InvalidOperationException("The single-face edge must be named in the refusal.");
        await Assert.That(detail.Edge).IsEqualTo(edge);
        await Assert.That(detail.Reason).IsEqualTo(BrepSelectedRoundUnblendableReason.NotTwoFaces);

        var acceptedLegacy = BrepOperations.TryRoundSelectedEdges(input, rounds, out var resultLegacy, out var facesLegacy);
        await Assert.That(acceptedLegacy).IsFalse();
        await Assert.That(resultLegacy).IsNull();
        await Assert.That(facesLegacy.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }
}
