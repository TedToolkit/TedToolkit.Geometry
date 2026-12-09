// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the placed revolution path through solidcore-tess/src/pole.rs and mesher/poles.rs.

using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PlacedRevolutionPlanPoleTests
{
    /// <summary>Evaluates a separate exact apex normal for each triangle of a placed linear revolution.</summary>
    [Test]
    [Arguments(false, false, false, false)]
    [Arguments(true, false, true, false)]
    [Arguments(false, true, false, true)]
    [Arguments(true, true, true, true)]
    public async Task Should_keep_the_placed_profile_clock_and_directional_apex(bool profileFirst, bool apexAtEnd,
        bool mirror, bool reversed)
    {
        var (face, placed, fixedApex, normalSign) = CreateFace(profileFirst, apexAtEnd, mirror, reversed);
        var plan = new SurfaceTessellationPlan([face, OtherFace()], [new([fixedApex], [7])]);
        var serial = plan.Evaluate();
        var parallel = plan.EvaluateParallel(2);
        await Assert.That(serial.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(parallel.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(serial.Triangles.Select(triangle => triangle.Face).SequenceEqual([7, 7, 11])).IsTrue();
        await Assert.That(parallel.Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        await Assert.That(parallel.CornerNormals.SequenceEqual(serial.CornerNormals)).IsTrue();
        await Assert.That(parallel.Vertices.SequenceEqual(serial.Vertices)).IsTrue();

        // The R10/H20 profile of issue #24803 gives the known meridian slope.
        // The two directional feet are at zero and pi/3, including one periodic crossing.
        var unit = normalSign / Math.Sqrt(5);
        Vector3d[] expected = [new(2 * unit, 0, unit), new(unit, Math.Sqrt(3) * unit, unit)];
        for (var i = 0; i < expected.Length; i++)
        {
            var vertex = serial.Vertices[serial.Triangles[i].A];
            await Assert.That(new Point3d(vertex.X, vertex.Y, vertex.Z)).IsEqualTo(fixedApex);
            var actual = serial.CornerNormals[i].A;
            await Assert.That(actual.HasValue).IsTrue();
            await Assert.That(actual.GetValueOrDefault().Subtract(placed.Transform(expected[i])).Length).IsLessThan(1e-12);
        }
        var welded = plan.EvaluateWeldedParallel(2);
        await Assert.That(welded.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(welded.Triangles.Select(triangle => triangle.Face).SequenceEqual([7, 7, 11])).IsTrue();
        await Assert.That(welded.EdgeVertices[0][0]).IsEqualTo(welded.Triangles[0].A);
    }

    /// <summary>Verifies the per-triangle limit normals of quadratic meridians that leave the axis at first or second order.</summary>
    [Test]
    [Arguments(true, true, false, false, false)]
    [Arguments(true, false, true, true, false)]
    [Arguments(true, true, true, false, true)]
    [Arguments(false, true, false, false, false)]
    [Arguments(false, false, true, true, true)]
    public async Task Should_keep_quadratic_revolution_facets_and_their_directional_pole_normals(bool tangent,
        bool profileFirst, bool apexAtEnd, bool mirror, bool reversed)
    {
        // For profile-first, the pinned r=z²/10 meridian tends to minus the radial direction.
        // The other meridian has dr/dz=1/2 at the pole and thus a nonzero axial normal component.
        var style = tangent ? Meridian.QuadraticTangent : Meridian.QuadraticRadial;
        var radial = tangent ? 1 : 2 / Math.Sqrt(5);
        var axial = tangent ? 0 : 1 / Math.Sqrt(5);
        await AssertQuadraticPoleNormals(CreateFace(profileFirst, apexAtEnd, mirror, reversed, style), radial, axial);
    }

    /// <summary>Verifies the native 45-degree cone's directional normals when its first profile derivative vanishes.</summary>
    [Test]
    [Arguments(true, false, false, false)]
    [Arguments(false, true, true, false)]
    [Arguments(true, true, false, true)]
    public async Task Should_keep_the_third_order_pole_when_the_quadratic_meridian_starts_at_rest(bool profileFirst,
        bool apexAtEnd, bool mirror, bool reversed)
    {
        // The pinned Kind::Cone has r=z=10s², giving (-cos θ, -sin θ, 1) / sqrt(2) in profile-first order.
        var unit = 1 / Math.Sqrt(2);
        await AssertQuadraticPoleNormals(CreateFace(profileFirst, apexAtEnd, mirror, reversed, Meridian.QuadraticStationary), unit, unit);
    }

    private static async Task AssertQuadraticPoleNormals(
        (SurfaceTessellationFace Face, Transform3d Placement, Point3d Apex, int Sign) fixture, double radial, double axial)
    {
        var (face, placed, fixedApex, sign) = fixture;
        var plan = new SurfaceTessellationPlan([face, OtherFace()], [new([fixedApex], [7])]);
        var mesh = plan.Evaluate();
        var parallel = plan.EvaluateParallel(2);
        var welded = plan.EvaluateWeldedParallel(2);
        await Assert.That(mesh.UnmeshedFaces).IsEmpty();
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).SequenceEqual([7, 7, 11])).IsTrue();
        await Assert.That(parallel.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();
        await Assert.That(parallel.Vertices.SequenceEqual(mesh.Vertices)).IsTrue();
        await Assert.That(parallel.CornerNormals.SequenceEqual(mesh.CornerNormals)).IsTrue();
        await Assert.That(welded.Triangles.Select(triangle => triangle.Face).SequenceEqual([7, 7, 11])).IsTrue();

        Vector3d[] expected = [new(-radial, 0, axial), new(-.5 * radial, -.5 * Math.Sqrt(3) * radial, axial)];
        for (var i = 0; i < expected.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var vertex = mesh.Vertices[triangle.A];
            await Assert.That(new Point3d(vertex.X, vertex.Y, vertex.Z)).IsEqualTo(fixedApex);
            await Assert.That(welded.EdgeVertices[0][0]).IsEqualTo(welded.Triangles[i].A);
            var normal = mesh.CornerNormals[i].A;
            await Assert.That(normal.HasValue).IsTrue();
            await Assert.That(normal.GetValueOrDefault().Subtract(placed.Transform(expected[i].Scale(sign))).Length)
                .IsLessThan(1e-12);
        }
    }

    /// <summary>Refuses only the face whose held apex or angular axis does not match the linear revolution.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_unproved_placed_revolution_pole(bool wrongAxis)
    {
        var (face, _, apex, _) = CreateFace(profileFirst: true, apexAtEnd: false, mirror: false, reversed: false);
        var node = face.Nodes[0];
        node = wrongAxis ? node with { PoleRule = TessellationPoleRule.LimitAlongU } :
            node with { FixedPosition = new Point3d(apex.X + .125, apex.Y, apex.Z) };
        var plan = new SurfaceTessellationPlan([face with { Nodes = face.Nodes.SetItem(0, node) }, OtherFace()]);
        var mesh = plan.EvaluateParallel(2);
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).SequenceEqual([11])).IsTrue();
        var refusal = mesh.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(7);
        await Assert.That(refusal.Reason.Contains("fixed axis endpoint", StringComparison.Ordinal)).IsTrue();
    }

    private static (SurfaceTessellationFace Face, Transform3d Placement, Point3d Apex, int Sign) CreateFace(
        bool profileFirst, bool apexAtEnd, bool mirror, bool reversed, Meridian meridian = Meridian.Linear)
    {
        var quadratic = meridian != Meridian.Linear;
        Point3d apex = quadratic ? new(0, 0, 0) : new(0, 0, 20);
        Point3d rim = quadratic ? new(10, 0, 10) : new(10, 0, 0);
        Point3d[] controls = meridian switch
        {
            Meridian.QuadraticTangent => [apex, new(0, 0, 5), rim],
            Meridian.QuadraticRadial => [apex, new(2.5, 0, 5), rim],
            Meridian.QuadraticStationary => [apex, apex, rim],
            _ => [apex, rim],
        };
        if (apexAtEnd)
            Array.Reverse(controls);
        var profile = quadratic ? new BSplineCurve(2, controls, [2, 2, 2, 5, 5, 5]) :
            new BSplineCurve(1, controls, [2, 2, 5, 5]);
        var placement = (mirror ? Transform3d.Identity.Scale(new(-1, 1, 1)) : Transform3d.Identity).Translate(new(5, 8, -3));
        var surface = new PlacedRevolutionSurface3d(profile, apex, new(0, 0, 3), placement, profileFirst);
        var fixedApex = placement.Transform(apex);
        var sign = (profileFirst ^ reversed ? -1 : 1) * (apexAtEnd ? 1 : -1);
        var swap = (sign < 0) ^ mirror;
        var poleAt = apexAtEnd ? 5 : 2;
        var rimAt = apexAtEnd ? 2 : 5;
        var poleRule = profileFirst ? TessellationPoleRule.LimitAlongV : TessellationPoleRule.LimitAlongU;
        return (new(7, surface,
            [new(Chart(poleAt, 0), fixedApex, PoleRule: poleRule), new(Chart(rimAt, Math.Tau - Math.PI / 6)),
                new(Chart(rimAt, Math.PI / 6)), new(Chart(rimAt, Math.PI / 2))],
            swap ? [(0, 2, 1), (0, 3, 2)] : [(0, 1, 2), (0, 2, 3)], reversed), placement, fixedApex, sign);

        Point2d Chart(double axial, double angle) => profileFirst ? new(axial, angle) : new(angle, axial);
    }

    private static SurfaceTessellationFace OtherFace() => new(11, null,
        [new(default, new(50, 0, 0)), new(default, new(51, 0, 0)), new(default, new(50, 1, 0))], [(0, 1, 2)]);

    private enum Meridian
    {
        Linear,
        QuadraticRadial,
        QuadraticTangent,
        QuadraticStationary,
    }
}
