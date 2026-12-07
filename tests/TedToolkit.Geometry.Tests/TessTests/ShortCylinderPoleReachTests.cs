// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/mesh_tests.rs::a_short_cylinder_keeps_both_rims_when_its_vertices_have_a_larger_tolerance.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class ShortCylinderPoleReachTests
{
    private const double Radius = .65;
    private const double Height = .00044;
    private const double VertexTolerance = .0018;
    private const double ChordTolerance = .01;
    private const double HeightAllowance = Height * 1e-9;

    /// <summary>Retains both sampled rims on the closed quality mesh of a cylinder shorter than its vertex tolerance.</summary>
    [Test]
    public async Task Should_keep_both_rims_when_the_vertex_tolerance_exceeds_the_height()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, Radius, Height));
        var record = source with { Vertices = [.. source.Vertices.Select(vertex => vertex with { Tolerance = VertexTolerance })] };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var wall = record.Faces.IndexOf(record.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord));

        var mesh = BrepTessellator.CreateMesh(record, new BrepMeshSpecification(ChordTolerance), modelSize: 2);

        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.OpenEdges).IsEqualTo(0);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.Volume).IsGreaterThan(0);
        var wallTriangles = mesh.Triangles.Where(triangle => triangle.Face == wall).ToArray();
        await Assert.That(wallTriangles.Length).IsGreaterThan(0);
        var wallSides = new HashSet<(int, int)>();
        foreach (var triangle in wallTriangles)
        {
            wallSides.Add(Side(triangle.A, triangle.B));
            wallSides.Add(Side(triangle.B, triangle.C));
            wallSides.Add(Side(triangle.C, triangle.A));
        }

        var rims = record.Edges.Select((edge, index) => (Edge: edge, Index: index))
            .Where(item => item.Edge.StartVertex is int start && item.Edge.EndVertex == start)
            .OrderBy(item => record.Vertices[item.Edge.StartVertex!.Value].Point.Z).ToArray();
        await Assert.That(rims.Length).IsEqualTo(2);
        for (var i = 0; i < rims.Length; i++)
        {
            var samples = mesh.EdgeVertices[rims[i].Index];
            await Assert.That(samples.Length).IsGreaterThan(3);
            await Assert.That(samples[0]).IsEqualTo(samples[^1]);
            var z = i * Height;
            await Assert.That(samples.All(index => Math.Abs(mesh.Vertices[index].Z - z) <= HeightAllowance)).IsTrue();
            for (var j = 1; j < samples.Length; j++)
                await Assert.That(wallSides.Contains(Side(samples[j - 1], samples[j]))).IsTrue();
        }

        static (int, int) Side(int first, int second) => (Math.Min(first, second), Math.Max(first, second));
    }

    /// <summary>Uses exact pole reach on the short cylinder and retains vertex-supplied reach on conical and spherical charts.</summary>
    [Test]
    public async Task Should_exclude_only_the_cylinder_from_tolerance_based_pole_reach()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, Radius, Height);
        var wall = cylinder.Faces.ToArray().Single(face => face.SurfaceLabel is CylinderFaceLabel);
        var surface = wall.Surface;
        var middle = surface.ActiveSurfaceBounds.Midpoint;
        var poles = new SurfaceChartPoles(surface);
        var withReach = poles.BindReach(ChordTolerance, [(middle, VertexTolerance)]);
        var exact = poles.BindReach(ChordTolerance, null);
        await Assert.That(withReach(middle, SurfaceParameterAxis.V)).IsTrue();
        await Assert.That(exact(middle, SurfaceParameterAxis.V)).IsFalse();
        await Assert.That(BrepTessellator.UsesVertexToleranceForBoundaryPoles(wall)).IsFalse();

        var cone = BrepPrimitives.CreateCone(Frame3d.Identity, 3, 0, 5);
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 4);
        foreach (var poleFace in new[]
        {
            cone.Faces.ToArray().Single(face => face.SurfaceLabel is ConeFaceLabel),
            sphere.Faces.ToArray().Single(face => face.SurfaceLabel is SphereFaceLabel),
        })
        {
            await Assert.That(BrepTessellator.UsesVertexToleranceForBoundaryPoles(poleFace)).IsTrue();
            var bounds = poleFace.Surface.ActiveSurfaceBounds;
            var chart = new SurfaceChartPoles(poleFace.Surface);
            await Assert.That(chart.TryClassify(new(bounds.U.Midpoint, bounds.V.Max), SurfaceParameterAxis.U, 0, out var collapsed))
                .IsTrue();
            await Assert.That(collapsed).IsTrue();
        }
    }
}
