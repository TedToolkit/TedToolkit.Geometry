// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the default-seam rods in solidcore-ops/tests/boolean.rs for the wall classification stage.

namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanParallelCylinderSplitRimWallTests
{
    [Test]
    [Arguments(1.01e-5)]
    [Arguments(1.2e-5)]
    public async Task Should_classify_the_wall_strips_even_when_both_rims_are_split(double overlap)
    {
        var first = Rod(26);
        var second = Rod(36 - overlap);
        var intersections = ProtoTopologyManager.IntersectBodyFaces(first, second, Brep.DefaultTolerance,
            applyBooleanStripRules: true);
        var classified = Brep.ClassifyBooleanFaces(intersections, Brep.DefaultTolerance);

        await CheckWall(classified.First, second, 2);
        var splitStrip = (await CheckWall(classified.Second, first, 1)).Single();
        var body = classified.Second.Body;
        var loop = body.GetLoop(body.GetFace(splitStrip).Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(6);
        var heights = loop.Edges.ToArray().Select(use =>
        {
            var edge = body.GetEdge(use.Edge);
            return (Start: body.GetVertex(edge.StartVertex!.Value).Point.Z, End: body.GetVertex(edge.EndVertex!.Value).Point.Z);
        }).ToArray();
        await Assert.That(heights.Count(edge => Math.Abs(edge.Start - edge.End) > 59)).IsEqualTo(2);
        await Assert.That(heights.Count(edge => Math.Abs(edge.Start - 30) < 1e-9 && Math.Abs(edge.End - 30) < 1e-9)).IsEqualTo(2);
        await Assert.That(heights.Count(edge => Math.Abs(edge.Start + 30) < 1e-9 && Math.Abs(edge.End + 30) < 1e-9)).IsEqualTo(2);
        await Assert.That(body.TryGetParallelCylinderStripWitness(splitStrip, first, out var witness)).IsTrue();
        await Assert.That(witness.X).IsEqualTo(36 - overlap - 5 - .002).Within(1e-10);
        await Assert.That(witness.Z).IsEqualTo(0d).Within(1e-10);
        var region = first.ClassifyPoint(witness).Region;
        await Assert.That(region.HasValue && !first.GetRegion(region.Value).IsVoid).IsTrue();
    }

    private static async Task<BrepFaceId[]> CheckWall(BooleanFragmentBody fragments, Brep opposite, int stripCount)
    {
        var body = fragments.Body;
        var wall = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel)
            .Select(id => (Id: id, Area: body.GetFaceArea(id))).ToArray();
        var slender = wall.Where(face => face.Area < 2).ToArray();
        await Assert.That(wall.Length).IsEqualTo(3);
        await Assert.That(slender.Length).IsEqualTo(stripCount);
        foreach (var (id, area) in wall)
        {
            await Assert.That(fragments.Locations[id.Index]).IsEqualTo(area < 2 ? BooleanFaceLocation.Inside : BooleanFaceLocation.Outside);
            if (area >= 2)
                await Assert.That(body.TryGetParallelCylinderStripWitness(id, opposite, out _)).IsFalse();
        }
        return slender.Select(face => face.Id).ToArray();
    }

    private static Brep Rod(double x) => BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(x, 0, -30)), 5, 60);
}
