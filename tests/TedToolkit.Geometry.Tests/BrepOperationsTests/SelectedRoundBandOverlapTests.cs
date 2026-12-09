// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the narrow-box case of solidcore-ops/tests/blend.rs and planar_bands.rs's overlap guard.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedRoundBandOverlapTests
{
    /// <summary>Identifies both input edges, their common face and the first-contact radius on the pinned narrow box.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_closed_band_contact_on_the_shared_face(bool reverse)
    {
        var (body, record, first, second) = NarrowBox();
        var shared = body.GetRadialEdgeUses(first).ToArray().Select(use => use.Face)
            .Intersect(body.GetRadialEdgeUses(second).ToArray().Select(use => use.Face)).Single();
        var before = JsonSerializer.Serialize(record);
        BrepEdgeRound[] rounds = reverse ? [new(second, 1.5), new(first, 1.5)] : [new(first, 1.5), new(second, 1.5)];

        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, rounds, out var rounded, out var faces, out var refusal);

        await Assert.That(success).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        var detail = (BrepSelectedRoundRefusal.BandsOverlap)refusal!;
        await Assert.That((detail.FirstEdge, detail.SecondEdge)).IsEqualTo((rounds[0].Edge, rounds[1].Edge));
        await Assert.That(detail.SharedFace).IsEqualTo(shared);
        await Assert.That(detail.EdgeMidpoint).IsEqualTo(new Coordinate3(15, reverse ? 2 : 0, 10));
        await Assert.That(detail.FacePoint).IsEqualTo(new Coordinate3(15, 1, 10));
        await Assert.That(detail.ContactRadius).IsEqualTo(1d);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    /// <summary>Keeps a supported positive result below contact, including the expected quarter-round material removal.</summary>
    [Test]
    public async Task Should_round_both_edges_below_the_contact_radius()
    {
        const double radius = .99;
        var (_, record, first, second) = NarrowBox();

        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(first, radius), new(second, radius)],
            out var rounded, out var faces, out var refusal);

        await Assert.That(success).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(faces.Length).IsEqualTo(2);
        var result = rounded!;
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var decoded = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(decoded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(decoded.GetVolume(1e-10)).IsEqualTo(600 - 60 * radius * radius * (1 - Math.PI / 4)).Within(1e-8);
    }

    /// <summary>Declines the overlap diagnosis at contact, inside roundoff, or outside the proved paired-band selection.</summary>
    [Test]
    [Arguments("contact")]
    [Arguments("roundoff")]
    [Arguments("diagonal")]
    [Arguments("different-radii")]
    [Arguments("individual-band-overflow")]
    public async Task Should_keep_other_geometry_out_of_the_band_overlap_diagnosis(string scenario)
    {
        var (body, record, first, second) = NarrowBox();
        BrepEdgeRound[] rounds = scenario switch
        {
            "contact" => [new(first, 1), new(second, 1)],
            "roundoff" => [new(first, Math.BitIncrement(1)), new(second, Math.BitIncrement(1))],
            "diagonal" => [new(first, 1.5), new(Pick(body, new(15, 2, 0)), 1.5)],
            "different-radii" => [new(first, .8), new(second, 1.3)],
            _ => [new(first, 2.25), new(second, 2.25)],
        };

        _ = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, rounds, out _, out _, out var refusal);
        await Assert.That(refusal is BrepSelectedRoundRefusal.BandsOverlap).IsFalse();
    }

    private static (Brep Body, BrepRecord Record, BrepEdgeId First, BrepEdgeId Second) NarrowBox()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 2, 10);
        return (body, BrepConverter.ToRecordWithRadialUses(body), Pick(body, new(15, 0, 10)), Pick(body, new(15, 2, 10)));
    }

    private static BrepEdgeId Pick(Brep body, Point3d midpoint) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Evaluate(.5)) == midpoint;
        });
}
