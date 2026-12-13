// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class BrepBlendFaceLogTests
{
    private const double Tolerance = 2e-5;

    [Test]
    public async Task Should_record_the_native_circular_chamfer_face_only_after_insertion()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord("native_circular_chamfer",
            "TEDTOOLKIT_CIRCULAR_CHAMFER_REFERENCE", "cylinder-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["cylinder-ridge"].Single());
        var log = new BrepBlendFaceLog();
        await Assert.That(log.Last.IsEmpty).IsTrue();
        var size = ChamferSize.FromSetbacks(.75, .75);
        var support = new BrepFaceId((int)native["equal"][0]);
        var before = Record(body);
        await Assert.That(ExactRoundBuilder.TryInsertCircularChamfer(body, edge, support, size,
            out var plain, out var plainFace, Tolerance)).IsTrue();
        await Assert.That(log.Sessions.Count).IsEqualTo(0);
        await Assert.That(ExactRoundBuilder.TryInsertCircularChamfer(body, edge, support, size,
            log, out var logged, out var made, Tolerance)).IsTrue();
        await Assert.That(made).IsEqualTo(plainFace);
        await Assert.That(log.Last.Single()).IsEqualTo(new BrepMadeBlendFace(made, BrepBlendFaceKind.Chamfer));
        await Assert.That(Record(logged!)).IsEqualTo(Record(plain!));
        var projector = new SurfaceProjector(logged!.GetFace(log.Last[0].Face).Surface);
        foreach (var p in native["equal"][2..].Chunk(3))
            await Assert.That(projector.TryProject(new(p[0], p[1], p[2]), out _, Tolerance)).IsTrue();

        var sessions = log.Sessions;
        var fold = new BrepFaceId((int)native["fold"][0]);
        await Assert.That(ExactRoundBuilder.TryInsertCircularChamfer(body, edge, fold,
            ChamferSize.FromSetbacks(3.5, .8), log, out var invalid, out _, Tolerance)).IsFalse();
        await Assert.That(invalid).IsNull();
        await Assert.That(log.Sessions.Count).IsEqualTo(1);
        await Assert.That(log.Last.SequenceEqual(sessions.Single())).IsTrue();
        await Assert.That(Record(body)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_keep_ordered_native_chamfer_and_exact_round_sessions_across_a_refusal()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord("native_rational_chamfer",
            "TEDTOOLKIT_RATIONAL_CHAMFER_REFERENCE", "chamfer-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edges = native["chamfer-ridge"].Select(i => new BrepEdgeId((int)i)).Reverse().ToArray();
        var support = body.GetRadialEdgeUses(edges[0]).ToArray().Single(use => body.GetFace(use.Face).Plane is not null).Face;
        var values = native["unequal"];
        var log = new BrepBlendFaceLog();
        await Assert.That(ExactRoundBuilder.TryInsertExactConicChamferRim(body, edges, support, values[0], values[1],
            log, out var chamfered, Tolerance)).IsTrue();
        var saved = log.Sessions;
        var chamfers = saved.Single();
        var pointsByFace = values[2..].Chunk(27).ToArray();
        await Assert.That(pointsByFace.Length).IsGreaterThan(1);
        await Assert.That(chamfers.Length).IsEqualTo(pointsByFace.Length);
        await Assert.That(chamfered!.Faces.Length).IsEqualTo((int)native["unequal-inserted"][0]);
        await Assert.That(chamfers.All(m => m.Kind == BrepBlendFaceKind.Chamfer)).IsTrue();
        await Assert.That(chamfers.Select(m => m.Face.Index).SequenceEqual(Enumerable.Range(body.Faces.Length, edges.Length))).IsTrue();
        var projectors = chamfers.ToDictionary(m => m.Face, m => new SurfaceProjector(chamfered!.GetFace(m.Face).Surface));
        var matched = new HashSet<BrepFaceId>();
        foreach (var group in pointsByFace)
        {
            await Assert.That(group.Length).IsEqualTo(27);
            var samples = group.Chunk(3).Select(p => new Point3d(p[0], p[1], p[2])).ToArray();
            var face = projectors.Single(pair => samples.All(p => pair.Value.TryProject(p, out _, Tolerance))).Key;
            await Assert.That(matched.Add(face)).IsTrue();
        }
        var rejected = native["crossing"];
        await Assert.That(ExactRoundBuilder.TryInsertExactConicChamferRim(body, edges, support, rejected[0], rejected[1],
            log, out var invalid, Tolerance)).IsFalse();
        await Assert.That(invalid).IsNull();
        await Assert.That(log.Sessions.Count).IsEqualTo(1);

        var (roundSolid, roundNative) = await SolidCoreReference.ReadRecord("native_exact_canal",
            "TEDTOOLKIT_NATIVE_EXACT_CANAL_REFERENCE", "conic-source");
        var sharp = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(roundSolid), validateTopology: true);
        var rim = roundNative["conic-ridge"].Select(i => new BrepEdgeId((int)i)).ToArray();
        await Assert.That(ExactRoundBuilder.TryInsertExactConicRim(sharp, rim, 1, log, out var rounded, Tolerance)).IsTrue();
        await Assert.That(log.Sessions.Count).IsEqualTo(2);
        await Assert.That(saved.Count).IsEqualTo(1);
        await Assert.That(log.Sessions[0].SequenceEqual(chamfers)).IsTrue();
        await Assert.That(log.Last.Length).IsEqualTo(rim.Length);
        await Assert.That(log.Last.Select(m => m.Face.Index).SequenceEqual(Enumerable.Range(sharp.Faces.Length, rim.Length))).IsTrue();
        foreach (var made in log.Last)
        {
            await Assert.That(made.Kind).IsEqualTo(BrepBlendFaceKind.ExactRound);
            await Assert.That(rounded!.GetFace(made.Face).SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Conic }).IsTrue();
        }
        await Assert.That(ExactRoundBuilder.TryInsertExactConicRim(sharp, rim.AsSpan(0, 1), 1, log, out _, Tolerance)).IsFalse();
        await Assert.That(log.Sessions.Count).IsEqualTo(2);
    }

    [Test]
    public async Task Should_report_the_replaced_cap_face_when_a_circular_chamfer_consumes_the_disk()
    {
        var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20));
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        if (body.ClosestEdgeTo(new(0, 10, 20)) is not { Edge: { } edge, Distance: <= 1e-8 })
            throw new InvalidOperationException("Expected a top rim on the native apex example.");
        var uses = body.GetRadialEdgeUses(edge).ToArray();
        await Assert.That(uses.Count(use => body.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel { Radius: 10 })).IsEqualTo(1);
        var support = uses.Single(use => body.GetFace(use.Face).Surface.ControlPoints.ToArray().All(p => p.Z == 20)).Face;
        var log = new BrepBlendFaceLog();
        await Assert.That(ExactRoundBuilder.TryInsertCircularChamfer(body, edge, support,
            ChamferSize.FromSetbacks(10, 10), log, out var result, out var made)).IsTrue();
        await Assert.That(result!.Faces.Length).IsEqualTo(body.Faces.Length);
        await Assert.That(log.Last.Single()).IsEqualTo(new BrepMadeBlendFace(made, BrepBlendFaceKind.Chamfer));
        await Assert.That(made).IsEqualTo(support);
        var cone = result!.GetFace(made).SurfaceLabel as ConeFaceLabel ?? throw new InvalidOperationException("Expected the replacement cone.");
        await Assert.That(cone.Frame.Origin).IsEqualTo(new Point3d(0, 0, 10));
        await Assert.That(cone.RadiusAtOrigin).IsEqualTo(10d);
        await Assert.That(cone.HalfAngleRadians).IsEqualTo(-Math.PI / 4);
    }

    private static string Record(Brep body) => JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
}
