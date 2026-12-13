// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays mesh_tests.rs::a_small_cylinder_mesh_stays_closed_at_a_coarse_chord (SolidCraft #258).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class SmallCylinderCoarseMeshTests
{
    /// <summary>Checks welded closure and both uses of every sampled side on the original coarse cylinder.</summary>
    [Test]
    [Arguments(.1)]
    [Arguments(.5)]
    public async Task Should_keep_a_small_cylinder_closed_at_a_coarse_chord(double chord)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, .25, 2);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var specification = new BrepMeshSpecification(chord);
        var modelSize = Math.Sqrt(4.5);
        var direct = BrepTessellator.CreateMesh(record, specification, modelSize);
        var prepared = BrepTessellator.PrepareQualityMesh(record, specification, modelSize).Evaluate();

        await Assert.That(direct.Triangles.Length).IsGreaterThan(0);
        await Assert.That(direct.CountFacesWithTriangles()).IsEqualTo(record.Faces.Length);
        await Assert.That(direct.GetSignedVolume()).IsGreaterThan(0);
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(prepared.EdgeVertices.Length).IsEqualTo(direct.EdgeVertices.Length);
        await Assert.That(direct.EdgeVertices.Length).IsEqualTo(record.Edges.Length);

        var uses = new Dictionary<(int Low, int High), List<(int Face, bool Forward)>>();
        foreach (var triangle in direct.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }

        await Assert.That(uses.All(side => side.Key.Low < side.Key.High && side.Value is [var first, var second] &&
            first.Forward != second.Forward)).IsTrue();

        for (var edge = 0; edge < record.Edges.Length; edge++)
        {
            var samples = direct.EdgeVertices[edge];
            var expectedOwners = record.Edges[edge].Uses!.Value.Select(use => use.Face).Order().ToArray();
            await Assert.That(samples.Length).IsGreaterThanOrEqualTo(2).Because($"edge {edge}");
            await Assert.That(prepared.EdgeVertices[edge].SequenceEqual(samples)).IsTrue().Because($"edge {edge}");
            await Assert.That(expectedOwners.Length).IsEqualTo(2).Because($"edge {edge}");
            await Assert.That(samples.Zip(samples.Skip(1), Side).All(side =>
                uses.TryGetValue(side, out var actual) && actual.Select(use => use.Face).Order().SequenceEqual(expectedOwners)))
                .IsTrue().Because($"edge {edge}");
        }

        void Add(int a, int b, int face)
        {
            var side = Side(a, b);
            if (!uses.TryGetValue(side, out var incidents))
                uses.Add(side, incidents = []);
            incidents.Add((face, a < b));
        }

        static (int Low, int High) Side(int a, int b) => a < b ? (a, b) : (b, a);
    }
}
