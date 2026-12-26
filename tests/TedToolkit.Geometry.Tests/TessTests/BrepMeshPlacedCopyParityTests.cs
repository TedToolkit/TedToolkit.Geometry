// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BrepMeshPlacedCopyParityTests
{
    // placed_copy.rs::a_mesh_moved_by_the_placement_is_its_copy_far_from_the_origin_too.
    [Test]
    [Arguments(0d, 0d, 0d)]
    [Arguments(2e6, -3e6, 1e6)]
    public async Task Should_measure_copy_tolerance_from_mesh_span_independently_of_placement(double x, double y, double z)
    {
        var mesh = Triangle(new(x, y, z));
        var placement = TurnedAndMoved(new(40, -7, 3));
        var placed = mesh.TransformRigid(placement);
        await Assert.That(mesh.IsPlacedCopy(placed, placement)).IsTrue();
        await Assert.That(mesh.IsPlacedCopy(placed, TurnedAndMoved(new(40 + 1e-4, -7, 3)))).IsFalse();
        await Assert.That(mesh.IsPlacedCopy(placed, TurnedAndMoved(new(40 + 1e-9, -7, 3)))).IsTrue();
    }

    [Test]
    public async Task Should_refuse_changed_indices_vertices_and_nonfinite_coordinates()
    {
        var mesh = Triangle(default);
        var identity = Transform3d.Identity;
        var changed = mesh with { Triangles = [new(0, 2, 1, 0)] };
        await Assert.That(mesh.IsPlacedCopy(changed, identity)).IsFalse();
        var longer = mesh with { Vertices = [.. mesh.Vertices, new(1, 1, 1)] };
        await Assert.That(mesh.IsPlacedCopy(longer, identity)).IsFalse();
        var empty = new BrepMesh([], [], []);
        await Assert.That(empty.IsPlacedCopy(empty, identity)).IsFalse();
        await Assert.That(mesh.IsPlacedCopy(mesh, identity.WithOrigin(new(double.NaN, 0, 0)))).IsFalse();
        var endless = mesh with { Vertices = [new(double.PositiveInfinity, 0, 0), mesh.Vertices[1], mesh.Vertices[2]] };
        await Assert.That(endless.IsPlacedCopy(endless, identity)).IsFalse();
    }

    [Test]
    public async Task Should_compare_rotated_normal_values_as_well_as_positions()
    {
        var mesh = Triangle(new(5, 6, 7)) with { CornerNormals = [new(new(0, 0, 1), new(1, 0, 0), new(0, 1, 0))] };
        var placement = TurnedAndMoved(new(40, -7, 3));
        var placed = mesh.TransformRigid(placement);
        await Assert.That(mesh.IsPlacedCopy(placed, placement)).IsTrue();
        var smooth = placed with { CornerNormals = [new(new(0, 0, 1), new(0, .6, .8), new(-1, 0, 0))] };
        await Assert.That(mesh.IsPlacedCopy(smooth, placement)).IsFalse();
        await Assert.That(mesh.IsPlacedCopy(placed with { CornerNormals = mesh.CornerNormals }, placement)).IsFalse();
        await Assert.That(mesh.IsPlacedCopy(placed with { CornerNormals = [] }, placement)).IsFalse();
        var absent = mesh with { CornerNormals = [new(null, new(1, 0, 0), new(0, 1, 0))] };
        var absentPlaced = absent.TransformRigid(placement);
        await Assert.That(absent.IsPlacedCopy(absentPlaced, placement)).IsTrue();
        await Assert.That(absent.IsPlacedCopy(placed, placement)).IsFalse();
    }

    [Test]
    public async Task Should_move_points_and_transform_directions_without_translation()
    {
        var placement = TurnedAndMoved(new(5, 6, 7));
        Point3d[] points = [new(1, 0, 0), new(0, 2, 3)];
        Vector3d[] vectors = [new(1, 0, 0), new(0, 0, 1)];
        placement.TransformPoints(points);
        placement.TransformDirections(vectors);
        await Assert.That(points[0]).IsEqualTo(new Point3d(5, 7, 7));
        await Assert.That(points[1]).IsEqualTo(new Point3d(3, 6, 10));
        await Assert.That(vectors[0]).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(vectors[1]).IsEqualTo(new Vector3d(0, 0, 1));
    }

    private static Transform3d TurnedAndMoved(Point3d origin) =>
        new(origin, new(0, 1, 0), new(-1, 0, 0), new(0, 0, 1));

    private static BrepMesh Triangle(Point3d at) => new(
        [new Coordinate3(at.X, at.Y, at.Z), new(at.X + 10, at.Y, at.Z), new(at.X, at.Y + 20, at.Z + 5)],
        [new(0, 1, 2, 0)], []);
}
