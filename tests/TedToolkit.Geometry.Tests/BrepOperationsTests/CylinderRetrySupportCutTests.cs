// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the smooth-End side traces for both successful b27 retries in solidcore-ops/tests/tangent_rollover.rs.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CylinderRetrySupportCutTests
{
    private const double Budget = 1e-6;

    /// <summary>Builds four complete cuts between the held stock vertices and the four independently clocked rail ends.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_each_cut_in_the_original_owner_and_its_end_plane(bool namedRetry)
    {
        var body = await ReadStock();
        var radius = namedRetry ? (2415 - Math.Sqrt(4_131_729)) / 196 - .01 : 1.94;
        var retry = ExactRoundBuilder.TryPrepareCylinderRetry(body, new(new(28), radius), Budget);
        await Assert.That(retry is not null).IsTrue();
        var prepared = retry!;
        var held = new[] { new BrepEdgeId(22), new BrepEdgeId(24), new BrepEdgeId(19) };
        var before = Array.ConvertAll(held, body.GetEdge);
        var cuts = ExactRoundBuilder.TryPrepareCylinderRetryEndCuts(body, prepared, Budget);
        await Assert.That(cuts is not null).IsTrue();
        var result = cuts!;
        foreach (var (cap, cut, rail, owner, side, vertex) in new[]
        {
            (result.Near, result.Near.Wall, prepared.Rails.Curved.Wall, 10, 24, 17),
            (result.Near, result.Near.Pocket, prepared.Rails.Curved.Pocket, 11, 22, 17),
            (result.Far, result.Far.Wall, prepared.Rails.Flat.Wall, 6, 19, 14),
            (result.Far, result.Far.Pocket, prepared.Rails.Flat.Pocket, 11, 19, 14),
        })
        {
            var curve = cut.Curve;
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            await Assert.That((cut.Owner.Index, cut.HeldSide.Index, cut.Corner.Index)).IsEqualTo((owner, side, vertex));
            await Assert.That(cut.RailParameter).IsEqualTo(rail.End.Parameters.Min);
            await Assert.That(curve.ControlPoints[0]).IsEqualTo(body.GetVertex(new(vertex)).Point);
            await Assert.That(curve.ControlPoints[^1]).IsEqualTo(rail.End.Point);
            await Assert.That((cut.OwnerParameters.DomainStart, cut.OwnerParameters.DomainEnd)).IsEqualTo((interval.Min, interval.Max));
            await Assert.That((cut.CapParameters.DomainStart, cut.CapParameters.DomainEnd)).IsEqualTo((interval.Min, interval.Max));
            await Assert.That(cut.OwnerLiftGap).IsLessThanOrEqualTo(Budget);
            await Assert.That(cut.CapLiftGap).IsLessThanOrEqualTo(Budget);
            var face = body.GetFace(cut.Owner);
            var regions = body.ClassifyFaceCurve(cut.Owner, new CurveOnSurface(face.Surface, cut.OwnerParameters), Budget);
            await Assert.That(regions.Intervals.Length).IsEqualTo(1);
            await Assert.That(regions.Intervals[0].Start.Classification.Vertex).IsEqualTo(cut.Corner);
            await Assert.That(regions.Intervals[0].End.Classification.Location).IsEqualTo(BrepFacePointLocation.Interior);
            var mid = cut.CapParameters.Evaluate(interval.Midpoint);
            await Assert.That(cap.Plane.Evaluate(mid.X, mid.Y).OffsetFrom(curve.Evaluate(interval.Midpoint)).Length)
                .IsLessThanOrEqualTo(cut.CapLiftGap + 1e-12);
        }
        await Assert.That(result.Near.Wall.Curve.Weights.IsEmpty).IsFalse();
        await Assert.That(result.Near.Pocket.Curve.Weights.IsEmpty).IsFalse();
        await Assert.That(result.Far.Wall.Curve.Degree).IsEqualTo(1);
        for (var i = 0; i < held.Length; i++)
        {
            var after = body.GetEdge(held[i]);
            await Assert.That(ReferenceEquals(before[i].Curve, after.Curve)).IsTrue();
            await Assert.That(before[i].Interval).IsEqualTo(after.Interval);
        }
    }

    /// <summary>Rejects a spatial endpoint that is displaced from the rail's held root.</summary>
    [Test]
    public async Task Should_refuse_a_displaced_rail_end_without_a_paired_clock()
    {
        var body = await ReadStock();
        var retry = ExactRoundBuilder.TryPrepareCylinderRetry(body, new(new(28), 1.94), Budget);
        await Assert.That(retry is not null).IsTrue();
        var prepared = retry!;
        var curved = prepared.Rails.Curved;
        var wrong = curved.Wall.End with { Point = curved.Wall.End.Point.Along(prepared.Near.EndPlane.Normal, .01) };
        var changed = prepared with { Rails = prepared.Rails with { Curved = curved with { Wall = curved.Wall with { End = wrong } } } };
        await Assert.That(ExactRoundBuilder.TryPrepareCylinderRetryEndCuts(body, changed, Budget) is null).IsTrue();
    }

    private static async Task<Brep> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "atomic_seed2_b27.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9FE37A98C25DC56A4BEEF9DA0952286526E8AE5645C3B547D7D0CC32682CF486");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(compressed);
        return BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b27")), validateTopology: true);
    }
}
