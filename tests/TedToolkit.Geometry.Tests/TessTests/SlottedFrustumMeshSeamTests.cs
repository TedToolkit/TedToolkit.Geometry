// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Extends the welded seam requirement in solidcore-tess/src/mesher/mesh_tests.rs (#258) to a clipped cone.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SlottedFrustumMeshSeamTests
{
    /// <summary>Retains a connected oriented mesh and every shared edge sample around a nonrectangular conical seam.</summary>
    [Test]
    [Arguments(1d, .05, 3d, 2050.282502909644)]
    [Arguments(.1, .05, 3d, 3011.768028517852)]
    [Arguments(1d, .12, 5d, 2050.282502909644)]
    [Arguments(.1, .12, 5d, 3011.768028517852)]
    public async Task Should_fill_a_slotted_frustum_without_changing_its_periodic_edge_samples(double inset, double chord,
        double maximumSide, double exactVolume)
    {
        var record = Stock(inset);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(exactVolume).Within(1e-6);
        var conic = Enumerable.Range(0, record.Faces.Length).Single(i => record.Faces[i].SurfaceLabel is ConeSurfaceRecord);
        var loop = record.Loops[record.Faces[conic].Loops.Single()];
        var seam = loop.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);

        var actual = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(chord, maximumEdgeLength: maximumSide));
        var structured = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(chord, maximumEdgeLength: maximumSide)
            { UseStructuredFaceGrids = true });
        await Assert.That(actual.CountFacesWithTriangles()).IsEqualTo(record.Faces.Length);
        await Assert.That(actual.EdgeVertices.Length).IsEqualTo(record.Edges.Length);
        var unchanged = actual.EdgeVertices.Zip(structured.EdgeVertices, (first, second) =>
            first.Select(index => actual.Vertices[index]).SequenceEqual(second.Select(index => structured.Vertices[index])));
        await Assert.That(unchanged.All(match => match)).IsTrue();

        var sides = new Dictionary<(int A, int B), (int Count, int Direction, int Triangle)>();
        var parents = Enumerable.Range(0, actual.Triangles.Length).ToArray();
        var used = new HashSet<int>();
        for (var i = 0; i < actual.Triangles.Length; i++)
        {
            var triangle = actual.Triangles[i];
            Add(triangle.A, triangle.B, i);
            Add(triangle.B, triangle.C, i);
            Add(triangle.C, triangle.A, i);
        }

        await Assert.That(sides.Values.All(side => side is { Count: 2, Direction: 0 })).IsTrue();
        var followsAuthoredEdges = actual.EdgeVertices.All(edge => edge.Length >= 2 &&
            edge.Zip(edge.Skip(1), (a, b) => sides.ContainsKey(Side(a, b))).All(covered => covered));
        await Assert.That(followsAuthoredEdges).IsTrue();
        await Assert.That(Enumerable.Range(0, actual.Triangles.Length).Select(Root).Distinct().Count()).IsEqualTo(1);
        await Assert.That(used.Count - sides.Count + actual.Triangles.Length).IsEqualTo(2);
        await Assert.That(HollowCylinderTests.MeasureMesh(actual).Volume).IsEqualTo(exactVolume).Within(.007 * exactVolume);

        void Add(int a, int b, int triangle)
        {
            used.Add(a);
            var side = Side(a, b);
            var prior = sides.GetValueOrDefault(side);
            if (prior.Count != 0)
                parents[Root(triangle)] = Root(prior.Triangle);
            sides[side] = (prior.Count + 1, prior.Direction + (a < b ? 1 : -1), triangle);
        }

        int Root(int i)
        {
            while (parents[i] != i)
            {
                parents[i] = parents[parents[i]];
                i = parents[i];
            }
            return i;
        }

        static (int, int) Side(int a, int b) => a <= b ? (a, b) : (b, a);
    }

    private static BrepRecord Stock(double inset)
    {
        var radiusShift = inset * Math.Sqrt(1.09);
        var frustum = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(0, 0, inset)),
            10 - .3 * inset - radiusShift, 4 + .3 * inset - radiusShift, 20 - 2 * inset);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, 6.8 - inset, -2)), 40, 20, 12 + inset);
        return BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(frustum), BrepConverter.ToRecordWithRadialUses(cutter),
            BrepBooleanOperation.Difference);
    }
}
