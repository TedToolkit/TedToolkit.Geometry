// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class PrepareNearFocalRoundPairTests
{
    /// <summary>Certifies both detached near-focal forms at the native guide clocks and their shared circular section.</summary>
    [Test]
    public async Task Should_preserve_both_authored_clocks_and_all_four_support_lifts_near_the_focal_radius()
    {
        const double tolerance = 8e-7;
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "atomic_seed2_b27.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9FE37A98C25DC56A4BEEF9DA0952286526E8AE5645C3B547D7D0CC32682CF486");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var record = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b27"));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var prepared = body.PrepareNearFocalRoundPair([new(new(28), 2.99), new(new(22), 2.99)], tolerance);

        await Assert.That(prepared).IsNotNull();
        var plan = prepared!;
        await Assert.That((plan.Pocket.Index, plan.Joint.Index, plan.TangentSeam.Index)).IsEqualTo((11, 17, 24));
        await CheckPatch(plan.Cylinder, 28, 10);
        await CheckPatch(plan.Plane, 22, 7);
        var join = new ParameterInterval(0, 1);
        var cylinder = plan.Cylinder.Form.CreateIsoCurveAtU(plan.Cylinder.Clock.Min);
        var plane = plan.Plane.Form.CreateIsoCurveAtU(plan.Plane.Clock.Max);
        await Assert.That(cylinder.TryBoundCorrespondenceGap(join, plane, join, out var seam)).IsTrue();
        await Assert.That(seam).IsLessThan(tolerance / 8);
        await Assert.That(plan.JointLift).IsLessThan(tolerance / 8);

        var lower = plan.LowerEnd;
        await Assert.That((lower.Face.Index, lower.OuterEdge.Index, lower.PocketEdge.Index)).IsEqualTo((9, 23, 27));
        await Assert.That(IsInterior(lower.OuterEdge, lower.OuterParameter)).IsTrue();
        await Assert.That(IsInterior(lower.PocketEdge, lower.PocketParameter)).IsTrue();
        await Assert.That(lower.Lift).IsLessThan(tolerance);
        await Assert.That((plan.UpperEnd.PlaneFace.Index, plan.UpperEnd.TangentRuling.Index, plan.UpperEnd.PocketContinuation.Index))
            .IsEqualTo((6, 20, 19));

        await Assert.That(body.PrepareNearFocalRoundPair([new(new(28), 2.5), new(new(22), 2.5)], tolerance)).IsNull();
        await Assert.That(body.PrepareNearFocalRoundPair([new(new(28), 3), new(new(22), 3)], tolerance)).IsNull();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((12, 29, 19));

        async Task CheckPatch(Brep.NearFocalRoundPatch patch, int edge, int owner)
        {
            await Assert.That((patch.Guide.Index, patch.OuterFace.Index)).IsEqualTo((edge, owner));
            await Assert.That(patch.Clock).IsEqualTo(body.GetEdge(new(edge)).Interval);
            await Assert.That((patch.Form.DegreeU, patch.Form.DegreeV)).IsEqualTo((3, 2));
            await Assert.That(patch.Form.ActiveSurfaceBounds.V).IsEqualTo(new ParameterInterval(0, 1));
            await Assert.That(patch.FormBound).IsLessThan(tolerance / 4);
            await CheckLift(patch.Form.CreateIsoCurveAtV(0), patch.OuterTrim, body.GetFace(new(owner)).Surface);
            await CheckLift(patch.Form.CreateIsoCurveAtV(1), patch.PocketTrim, body.GetFace(plan.Pocket).Surface);
        }

        async Task CheckLift(BSplineCurve rail, ICurve3d uv, BSplineSurface support)
        {
            var clock = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
            await Assert.That((uv.DomainStart, uv.DomainEnd)).IsEqualTo((clock.Min, clock.Max));
            var proved = CurveGapQueries.TryBoundLiftGapInDomain(rail, uv, support, support.ActiveSurfaceBounds, clock,
                tolerance, default, out var gap, allowPolynomialTaylor: true, usePolynomialPieces: true);
            await Assert.That(proved).IsTrue();
            await Assert.That(gap).IsLessThanOrEqualTo(tolerance);
        }

        bool IsInterior(BrepEdgeId id, double t)
        {
            var range = body.GetEdge(id).Interval;
            return range.Min < t && t < range.Max;
        }
    }
}
