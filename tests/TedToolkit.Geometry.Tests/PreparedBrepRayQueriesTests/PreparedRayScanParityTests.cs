// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native query/brep.rs::rays_kept_on_one_brep_hit_as_fresh_rays_do.

namespace TedToolkit.Geometry.Tests.PreparedBrepRayQueriesTests;

internal sealed class PreparedRayScanParityTests
{
    [Test]
    [Arguments(5d)]
    [Arguments(3d)]
    public async Task Should_match_fresh_rays_on_a_cylinder_with_unwritten_trims(double radius, CancellationToken cancellationToken)
    {
        var body = WithoutEdgeTrims(BrepPrimitives.CreateCylinder(Frame3d.Identity, radius, 20));
        var prepared = body.PrepareRayQueries();
        await CompareNativeScan(body, prepared, cancellationToken);
        var index = prepared.ReadPointIndex();
        await Assert.That(index).IsNotNull();
        await Assert.That(ReferenceEquals(index, prepared.ReadPointIndex())).IsTrue();
        var crossing = prepared.FindFaceHits(new(-30, 0, 10), new(1, 0, 0));
        await Assert.That(crossing.Length).IsEqualTo(2);
        await Assert.That(crossing[0].Distance).IsEqualTo(30 - radius).Within(1e-8);
        await Assert.That(crossing[1].Distance).IsEqualTo(30 + radius).Within(1e-8);

        var reversed = prepared.FindFaceHits(new(30, 0, 10), new(-1, 0, 0));
        await Assert.That(reversed.Length).IsEqualTo(2);
        await Assert.That(reversed[0].Distance).IsEqualTo(30 - radius).Within(1e-8);
        await Assert.That(reversed[1].Distance).IsEqualTo(30 + radius).Within(1e-8);
        await AssertOppositeSeams(body, prepared);

        // The smaller/larger cylinder has the same topology IDs, but a different snapshot.
        var other = WithoutEdgeTrims(BrepPrimitives.CreateCylinder(Frame3d.Identity, radius == 5 ? 3 : 5, 20));
        var otherPreparation = other.PrepareRayQueries();
        await Assert.That(ReferenceEquals(index, otherPreparation.ReadPointIndex())).IsFalse();
        await Assert.That(otherPreparation.FindFaceHits(new(-30, 0, 10), new(1, 0, 0))[0].Distance)
            .IsEqualTo(30 - (radius == 5 ? 3 : 5)).Within(1e-8);
    }

    [Test]
    public async Task Should_recover_missing_seam_occurrences_along_the_authored_cylinder_rims()
    {
        var original = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20);
        var body = WithoutEdgeTrims(original, seamOnly: true);
        var prepared = body.PrepareRayQueries();
        await AssertOppositeSeams(body, prepared);
        var crossing = prepared.FindFaceHits(new(-30, 0, 10), new(1, 0, 0));
        await Assert.That(crossing.Length).IsEqualTo(2);
        await Assert.That(crossing[0].Distance).IsEqualTo(25d).Within(1e-8);
        await Assert.That(crossing[1].Distance).IsEqualTo(35d).Within(1e-8);
        var expected = original.FindFaceHits(new(-30, 0, 10), new(1, 0, 0));
        await Assert.That(crossing.Select(hit => hit.Face).ToArray()).IsEquivalentTo(expected.Select(hit => hit.Face).ToArray());
    }

    private static async Task AssertOppositeSeams(Brep body, PreparedBrepRayQueries prepared)
    {
        var id = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(i => body.GetFace(new(i)).SurfaceLabel is CylinderFaceLabel));
        var face = body.GetFace(id);
        var loop = body.GetLoop(face.Loops[0]);
        var seam = Enumerable.Range(0, loop.TrimCount).GroupBy(i => loop.GetTrim(i).Edge).Single(group => group.Count() == 2);
        var region = prepared.ReadRegion(id);
        var coordinates = seam.Select(index =>
        {
            var curve = region.GetTrim(0, index).ParameterCurve;
            return curve.Evaluate(curve.DomainStart, SplineKnotSide.Right).X;
        }).Order().ToArray();
        var domain = face.Surface.ActiveSurfaceBounds;
        await Assert.That(coordinates[0]).IsEqualTo(domain.Min.X).Within(1e-10);
        await Assert.That(coordinates[1]).IsEqualTo(domain.Max.X).Within(1e-10);
        await Assert.That(region.IsInterior(domain.Midpoint)).IsTrue();
    }

    [Test]
    public async Task Should_match_fresh_rays_on_two_disjoint_material_regions(CancellationToken cancellationToken)
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-5, -5, 0)), 10, 10, 10);
        var ball = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(0, 0, 20)), 2);
        var body = WithoutEdgeTrims(Brep.Boolean(block, ball, BrepBooleanOperation.Union, 1e-7));
        var prepared = body.PrepareRayQueries();
        await CompareNativeScan(body, prepared, cancellationToken);
        await Assert.That(prepared.ReadPointIndex()).IsNotNull();
        var crossing = prepared.FindFaceHits(new(0, 0, -30), new(0, 0, 1));
        await Assert.That(crossing.Select(hit => Math.Round(hit.Distance, 6)).ToArray()).IsEquivalentTo(new[] { 30d, 40, 48, 52 });
    }

    private static async Task CompareNativeScan(Brep body, PreparedBrepRayQueries prepared, CancellationToken token)
    {
        var total = 0;
        for (var i = -6; i <= 6; i++)
        for (var j = -6; j <= 6; j++)
        {
            Compare(new(-30, i, 10 + j), new(1, 0, 0));
            Compare(new(i, j, -30), new(0, 0, 1));
            Compare(new(i, -30, 20 + .5 * j), new(0, 1, 0));
            Compare(new(i, j, 10), new(1, 1, .5));
        }
        await Assert.That(total).IsEqualTo(676);
        await Assert.That(Enumerable.Range(0, body.Loops.Length).Any(index =>
        {
            var loop = body.GetLoop(new(index));
            for (var i = 0; i < loop.TrimCount; i++)
                if (loop.GetTrim(i).Edge.HasValue && loop.GetTrim(i).ParameterCurve is null)
                    return true;
            return false;
        })).IsTrue();

        void Compare(Point3d origin, Vector3d direction)
        {
            token.ThrowIfCancellationRequested();
            var expected = body.FindFaceHits(origin, direction);
            var actual = prepared.FindFaceHits(origin, direction);
            if (!expected.AsSpan().SequenceEqual(actual))
                throw new InvalidOperationException($"Kept ray differs from a fresh query at {origin} along {direction}.");
            total++;
        }
    }

    private static Brep WithoutEdgeTrims(Brep body, bool seamOnly = false)
    {
        var loops = new BrepLoop[body.Loops.Length];
        for (var index = 0; index < loops.Length; index++)
        {
            var original = body.GetLoop(new(index));
            var trims = new BrepTrim[original.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = original.GetTrim(i);
                var seam = trim.Edge is { } id && (!seamOnly ||
                    body.GetRadialEdgeUses(id) is [var first, var second] && first.Face == second.Face);
                trims[i] = seam ? trim with { ParameterCurve = null! } : trim;
            }
            loops[index] = new(trims, original.Vertex);
        }
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), loops, body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }
}
