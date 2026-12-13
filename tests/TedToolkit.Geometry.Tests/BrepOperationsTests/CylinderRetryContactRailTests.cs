// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the analytic retry witnesses of solidcore-ops/tests/tangent_rollover.rs on the archived b27 supports.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CylinderRetryContactRailTests
{
    private const double Budget = 1e-6;

    /// <summary>Derives the continuation and centre query windows from the archived B-rep and selected edge alone.</summary>
    [Test]
    public async Task Should_prepare_the_retry_from_held_topology_instead_of_fixture_windows()
    {
        var body = await ReadStock();
        var radius = (2415 - Math.Sqrt(4_131_729)) / 196 - .01;
        var prepared = ExactRoundBuilder.TryPrepareCylinderRetry(body, new(new(28), radius), Budget);
        await Assert.That(prepared is not null).IsTrue();
        var retry = prepared!;
        await Assert.That((retry.Near.Vertex.Index, retry.Near.PlaneFace.Index, retry.Near.TangentRuling.Index,
            retry.Near.PocketContinuation.Index)).IsEqualTo((17, 7, 24, 22));
        await Assert.That((retry.Far.Vertex.Index, retry.Far.PlaneFace.Index, retry.Far.TangentRuling.Index,
            retry.Far.PocketContinuation.Index)).IsEqualTo((14, 6, 20, 19));
        await Assert.That(retry.CenterTransition.OffsetFrom(new Point3d(3, 39.44424235832822, 5.559313731722508)).Length)
            .IsLessThan(Budget);
        await Assert.That(retry.Rails.Curved.Wall.End.Point
            .OffsetFrom(new Point3d(.25229806913474206, 39.1325649664559, 5.704215138220464)).Length).IsLessThan(2 * Budget);
        await Assert.That(retry.Rails.Flat.Wall.End.Point
            .OffsetFrom(new Point3d(3.298834935174656, 39.462643493928056, 7.5)).Length).IsLessThan(2 * Budget);
        await CheckClock(retry.Rails.Curved);
        await CheckClock(retry.Rails.Flat);
    }

    /// <summary>Transports each SSI lift to its unshifted support and locates the six independent End roots.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_contact_rails_on_the_source_clocks(bool useNamedRetry)
    {
        var (body, rails) = await ReadRails(useNamedRetry);
        await Assert.That(rails.TransitionGap).IsLessThanOrEqualTo(Budget);
        await CheckClock(rails.Curved);
        await CheckClock(rails.Flat);

        var near = useNamedRetry ? new Point3d(.25229806913474206, 39.1325649664559, 5.704215138220464) :
            new Point3d(.25210520347331045, 39.13340354978376, 5.703774973664739);
        var pocket = useNamedRetry ? new Point3d(2.7853401980525123, 41.14922785958432, 4.645687622926998) :
            new Point3d(2.7803080600344874, 41.149101792760234, 4.645753794225391);
        var far = useNamedRetry ? new Point3d(3.298834935174656, 39.462643493928056, 7.5) :
            new Point3d(3.298749021908633, 39.46377676774073, 7.5);
        await Assert.That(rails.Curved.Wall.End.Point.OffsetFrom(near).Length).IsLessThan(2 * Budget);
        await Assert.That(rails.Curved.Pocket.End.Point.OffsetFrom(pocket).Length).IsLessThan(2 * Budget);
        await Assert.That(rails.Flat.Wall.End.Point.OffsetFrom(far).Length).IsLessThan(2 * Budget);
        await Assert.That(rails.Curved.Center.Evaluate(rails.Curved.Wall.End.Parameters.Min)
            .OffsetFrom(rails.Curved.CenterEnd.Point).Length).IsGreaterThan(1d);
        foreach (var (rail, faceIndex) in new[] { (rails.Curved.Wall, 10), (rails.Curved.Pocket, 11), (rails.Flat.Wall, 6), (rails.Flat.Pocket, 11) })
            await Assert.That(body.TryGetFaceParametersAtPoint(new(faceIndex), rail.End.Point, 2 * Budget, out _)).IsTrue();
    }

    /// <summary>Fits UV on the actual stock forms over the held cylinder, sphere and plane intervals.</summary>
    [Test]
    public async Task Should_prove_the_original_authored_chart_lifts_of_the_surviving_rails()
    {
        var (body, rails) = await ReadRails(useNamedRetry: true);
        foreach (var (branch, rail, face) in new[] { (rails.Curved, rails.Curved.Wall, 10), (rails.Curved, rails.Curved.Pocket, 11),
                     (rails.Flat, rails.Flat.Wall, 6), (rails.Flat, rails.Flat.Pocket, 11) })
        {
            var ok = ExactRoundBuilder.TryFitCylinderRetryStockTrim(rail, branch.TransitionParameter, body.GetFace(new(face)),
                Budget, out var uv, out var bound);
            await Assert.That(ok).IsTrue().Because($"authored lift on F{face}");
            await Assert.That(bound).IsLessThanOrEqualTo(Budget);
            await Assert.That(uv!.DomainStart).IsEqualTo(Math.Min(branch.TransitionParameter, rail.End.Parameters.Min));
            await Assert.That(uv.DomainEnd).IsEqualTo(Math.Max(branch.TransitionParameter, rail.End.Parameters.Min));
        }
    }

    private static async Task CheckClock(ExactRoundBuilder.CylinderRetryBranch branch)
    {
        foreach (var rail in new[] { branch.Wall, branch.Pocket })
        {
            await Assert.That(rail.Curve.Knots.SequenceEqual(branch.Center.Knots)).IsTrue();
            await Assert.That(rail.Curve.Weights.SequenceEqual(branch.Center.Weights)).IsTrue();
            await Assert.That((rail.Parameters.DomainStart, rail.Parameters.DomainEnd))
                .IsEqualTo((branch.Center.DomainStart, branch.Center.DomainEnd));
            await Assert.That(rail.LiftGap).IsLessThanOrEqualTo(Budget);
            foreach (var parameter in new[] { branch.TransitionParameter, rail.End.Parameters.Min, branch.CenterEnd.Parameters.Min })
            {
                var site = rail.Parameters.Evaluate(parameter);
                var lifted = rail.LiftSupport.Evaluate(site.X, site.Y);
                await Assert.That(lifted.OffsetFrom(rail.Curve.Evaluate(parameter)).Length).IsLessThanOrEqualTo(rail.LiftGap + 1e-12);
            }
        }
    }

    private static async Task<(Brep Body, ExactRoundBuilder.CylinderRetryRails Rails)> ReadRails(bool useNamedRetry)
    {
        var body = await ReadStock();
        var cylinderLabel = (CylinderFaceLabel)body.GetFace(new(10)).SurfaceLabel!;
        var sphereLabel = (SphereFaceLabel)body.GetFace(new(11)).SurfaceLabel!;
        var cylinder = new CylinderSurface3d(cylinderLabel.Frame, cylinderLabel.Radius);
        var sphere = new SphereSurface3d(sphereLabel.Frame, sphereLabel.Radius);
        var top = body.GetFace(new(6)).Plane!;
        var guide = body.GetEdge(new(28));
        var near = guide.Curve.EvaluateJet(guide.Interval.Min, SplineKnotSide.Right);
        var far = guide.Curve.EvaluateJet(guide.Interval.Max, SplineKnotSide.Left);
        var radius = useNamedRetry ? (2415 - Math.Sqrt(4_131_729)) / 196 - .01 : 1.94;
        var offsetSphere = new SphereSurface3d(sphere.Frame, sphere.Radius + radius);
        var offsetCylinder = new CylinderSurface3d(cylinder.Frame, cylinder.Radius - radius);
        var sphereDomain = new Bounds2d(-1.72, .34, -1.42, .57);
        var curved = SurfaceIntersections.IntersectSphereCylinder(offsetSphere, sphereDomain, offsetCylinder,
            new Bounds2d(0, 10.4, Math.PI / 2, 11.2), Budget);
        var offsetPlane = new PlanarSurface3d(new(3, 39, 7.5 - radius), new(1, 0, 0), new(0, 1, 0));
        var planeWindow = new Bounds2d(0, 0, .5, 1);
        var flat = SurfaceIntersections.IntersectSpherePlane(offsetSphere, sphereDomain, offsetPlane, planeWindow, Budget);
        var transition = new Point3d(3, 50 - Math.Sqrt(43.5 + 35 * radius), 7.5 - radius);
        var rails = ExactRoundBuilder.TryBuildCylinderRetryRails(curved, flat, cylinder, sphere, top, offsetPlane, planeWindow,
            new(near.Position, near.FirstDerivative), new(far.Position, far.FirstDerivative.Scale(-1)), transition, radius, Budget);
        await Assert.That(rails is not null).IsTrue();
        return (body, rails!);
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
