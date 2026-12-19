// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the compact planar face cases in solidcore-tess/src/mesher/mesh_tests.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CompactPlanarFacesTests
{
    private static readonly double BoxSize = Math.Sqrt(20 * 20 + 10 * 10 + 5 * 5);

    /// <summary>Uses just the eight corners and two triangles per face of a box in each compact mesh entry point.</summary>
    [Test]
    public async Task Should_mesh_the_compact_box_with_twelve_triangles()
    {
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 5));
        var chord = BoxSize * 2e-4;
        var specification = Compact(chord);
        var direct = BrepTessellator.CreateMesh(record, specification, BoxSize);
        var plan = BrepTessellator.PrepareQualityMesh(record, specification, BoxSize);
        var sizedQuality = BrepTessellator.CreateMesh(record,
            new(chord, maximumSideLength: 2) { CompactPlanarFaces = true }, BoxSize);
        var adaptive = BrepTessellator.Tessellate(record, new BrepTessellationOptions(chord)
        {
            CompactPlanarFaces = true,
            RefineSurfaceInterior = true,
            UseStructuredFaceGrids = true,
        });
        foreach (var mesh in new[] { direct, plan.Evaluate(), sizedQuality, adaptive })
        {
            await Assert.That(mesh.Triangles.Length).IsEqualTo(12);
            await Assert.That(mesh.Vertices.Length).IsEqualTo(8);
            await Assert.That(mesh.EdgeVertices.All(nodes => nodes.Length == 2)).IsTrue();
            await Assert.That(mesh.IsManifoldSolid()).IsTrue();
            await Assert.That(mesh.GetSignedVolume()).IsEqualTo(1_000).Within(1e-9);
        }

        var shaped = BrepTessellator.CreateMesh(record, new(chord), BoxSize);
        await Assert.That(shaped.Triangles.Length).IsGreaterThan(12);
        await Assert.That(shaped.GetSignedVolume()).IsEqualTo(1_000).Within(1e-9);
    }

    /// <summary>Keeps the adaptive length cap on an edge shared by two compact planes without adding interior points.</summary>
    [Test]
    public async Task Should_keep_the_explicit_adaptive_edge_length_when_planes_are_compact()
    {
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 5));
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(BoxSize * 2e-4, maximumEdgeLength: 2)
        {
            CompactPlanarFaces = true,
            RefineSurfaceInterior = true,
        });
        await Assert.That(mesh.EdgeVertices.All(nodes => nodes.Length > 2)).IsTrue();
        foreach (var edge in mesh.EdgeVertices)
            for (var i = 1; i < edge.Length; i++)
            {
                var a = mesh.Vertices[edge[i - 1]];
                var b = mesh.Vertices[edge[i]];
                var span = new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z);
                await Assert.That(span.Length).IsLessThanOrEqualTo(2 + 1e-12);
            }

        var boundary = mesh.EdgeVertices.SelectMany(nodes => nodes).ToHashSet();
        await Assert.That(boundary.SetEquals(Enumerable.Range(0, mesh.Vertices.Length))).IsTrue();
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
    }

    /// <summary>Uses the shared edge's circular samples for each cylinder cap and introduces no fill vertices.</summary>
    [Test]
    public async Task Should_fill_each_compact_disc_with_its_rim_samples_alone()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 5);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var faces = record.Faces.ToBuilder();
        for (var i = 0; i < faces.Count; i++)
        {
            var face = body.GetFace(new(i));
            if (face.SurfaceLabel is CylinderFaceLabel)
                continue;

            // SolidCore authors the caps as planes. Keep the managed primitive's original trim coordinates.
            var form = face.NurbsForm;
            var (origin, uAxis, vAxis) = form.EvaluateWithDerivatives(0, 0);
            var domain = form.ActiveSurfaceBounds;
            var plane = new PlaneSurfaceRecord(new(origin.X, origin.Y, origin.Z), new(uAxis.X, uAxis.Y, uAxis.Z),
                new(vAxis.X, vAxis.Y, vAxis.Z));
            faces[i] = faces[i] with
            {
                Plane = plane,
                Surface = null,
                ModeledDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
            };
        }
        record = record with { Faces = faces.MoveToImmutable() };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var size = Math.Sqrt(20 * 20 + 20 * 20 + 5 * 5);
        var mesh = BrepTessellator.CreateMesh(record, Compact(size * 1e-5), size);
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        var discs = Enumerable.Range(0, record.Faces.Length).Where(i => record.Faces[i].Plane is not null).ToArray();
        await Assert.That(discs.Length).IsEqualTo(2);
        foreach (var face in discs)
        {
            var triangles = mesh.Triangles.Where(triangle => triangle.Face == face).ToArray();
            var nodes = triangles.SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C }).ToHashSet();
            var rim = mesh.GetFaceEdges(face).SelectMany(edge => mesh.EdgeVertices[edge]).ToHashSet();
            await Assert.That(nodes.SetEquals(rim)).IsTrue();
            await Assert.That(nodes.All(index => Math.Abs(double.Hypot(mesh.Vertices[index].X, mesh.Vertices[index].Y) - 10) < 1e-6))
                .IsTrue();
            await Assert.That(nodes.Count).IsGreaterThan(16);
            await Assert.That(triangles.Length + 2).IsEqualTo(nodes.Count);
        }
    }

    /// <summary>Shapes an authored bilinear spline even when it occupies the same plane as the old box cap.</summary>
    [Test]
    public async Task Should_shape_an_authored_flat_spline_in_compact_mode()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 5);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var top = Enumerable.Range(0, body.Faces.Length).Single(i =>
            body.GetFace(new(i)).Plane is { Origin.Z: 5, AxisU.Z: 0, AxisV.Z: 0 });
        var original = record.Faces[top];
        var plane = body.GetFace(new(top)).Plane!;
        SplineSurfaceRecord spline = new(1, 1, [At(-100, -100), At(-100, 100), At(100, -100), At(100, 100)],
            [-100, -100, 100, 100], [-100, -100, 100, 100], []);
        record = record with { Faces = record.Faces.SetItem(top, original with { Surface = spline, Plane = null }) };

        var mesh = BrepTessellator.CreateMesh(record, Compact(BoxSize * 2e-4), BoxSize);
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(1_000).Within(1e-6);
        var rim = mesh.GetFaceEdges(top).SelectMany(edge => mesh.EdgeVertices[edge]).ToHashSet();
        var topNodes = mesh.Triangles.Where(triangle => triangle.Face == top)
            .SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C });
        await Assert.That(topNodes.Any(index => !rim.Contains(index))).IsTrue();

        Coordinate3 At(double u, double v) => new(
            plane.Origin.X + u * plane.AxisU.X + v * plane.AxisV.X,
            plane.Origin.Y + u * plane.AxisU.Y + v * plane.AxisV.Y,
            plane.Origin.Z + u * plane.AxisU.Z + v * plane.AxisV.Z);
    }

    /// <summary>Compacts a plate while keeping the welded sphere face and its shared rim samples.</summary>
    [Test]
    public async Task Should_keep_the_plate_and_sphere_join_closed()
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-30, -30, -10)), 60, 60, 10);
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(0, 0, 19.9)), 20);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(plate),
            BrepConverter.ToRecordWithRadialUses(sphere), BrepBooleanOperation.Union);
        var size = Math.Sqrt(2 * 60 * 60 + 49.9 * 49.9);
        var chord = size * 2e-4;
        var compact = BrepTessellator.CreateMesh(record, Compact(chord), size);
        var shaped = BrepTessellator.CreateMesh(record, new(chord), size);
        await Assert.That(compact.IsManifoldSolid()).IsTrue();
        await Assert.That(shaped.IsManifoldSolid()).IsTrue();
        await Assert.That(compact.Triangles.Length).IsLessThan(shaped.Triangles.Length);
        await Assert.That(compact.GetSignedVolume()).IsEqualTo(shaped.GetSignedVolume()).Within(1e-6 * shaped.GetSignedVolume());

        var curvedFaces = Enumerable.Range(0, record.Faces.Length).Where(i => record.Faces[i].Plane is null).ToArray();
        await Assert.That(curvedFaces.Length).IsGreaterThan(0);
        foreach (var face in curvedFaces)
        {
            await Assert.That(compact.Triangles.Count(triangle => triangle.Face == face))
                .IsEqualTo(shaped.Triangles.Count(triangle => triangle.Face == face));
            foreach (var edge in compact.GetFaceEdges(face).Where(edge => compact.EdgeFaces[edge].Length == 2))
                await Assert.That(compact.EdgeVertices[edge].Select(index => compact.Vertices[index])
                    .SequenceEqual(shaped.EdgeVertices[edge].Select(index => shaped.Vertices[index]))).IsTrue();
        }
    }

    private static BrepMeshSpecification Compact(double chord) => new(chord) { CompactPlanarFaces = true };
}
