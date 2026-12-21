// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native solidcore-ops/tests/stitch.rs::a_lifted_cube_lid_sews_only_within_the_requested_tolerance.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RequestedStitchToleranceTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments(1e-5, 1e-4)]
    [Arguments(1e-5, 1e-6)]
    [Arguments(1e-5, 1e-9)]
    [Arguments(2e-5, 1e-4)]
    [Arguments(2e-5, 1e-6)]
    [Arguments(2e-5, 1e-9)]
    [Arguments(5e-5, 1e-4)]
    [Arguments(5e-5, 1e-6)]
    [Arguments(5e-5, 1e-9)]
    public async Task Should_only_sew_the_lifted_cube_lid_within_the_requested_tolerance(double gap, double tolerance)
    {
        BrepRecord[] faces =
        [
            Sheet(default, Y, X), Sheet(new(0, 0, 1 + gap), X, Y),
            Sheet(default, X, Z), Sheet(new(0, 1, 0), Z, X),
            Sheet(default, Z, Y), Sheet(new(1, 0, 0), Y, Z),
        ];
        var result = BrepOperations.StitchAtRequestedTolerance(faces, tolerance);
        var joins = gap < tolerance;
        await Assert.That(result.IsClosed).IsEqualTo(joins);
        await Assert.That(result.OpenEdges.Length).IsEqualTo(joins ? 0 : 8);
        await Assert.That(result.Body.Faces.Length).IsEqualTo(6);
        await Assert.That(result.Body.Edges.Length).IsEqualTo(joins ? 12 : 16);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo(joins ? 8 : 12);
        foreach (var face in faces)
        {
            await Assert.That(face.Edges.Length).IsEqualTo(4);
            await Assert.That(face.Vertices.Length).IsEqualTo(4);
        }
    }

    [Test]
    public async Task Should_keep_authored_uncertainty_without_using_it_to_enlarge_the_explicit_sew_gap()
    {
        const double allowance = .008;
        const double gap = .01;
        const double requested = .001;
        var first = WithAllowance(Sheet(default, X, Y));
        var second = WithAllowance(Sheet(new(1 + gap, 0, 0), X, Y));
        var assembly = BrepOperations.Gather([first, second]);

        var strict = BrepOperations.StitchAtRequestedTolerance(assembly, requested);
        await Assert.That(strict.IsClosed).IsFalse();
        await Assert.That(strict.Body.Edges.Length).IsEqualTo(8);
        await Assert.That(strict.Body.Vertices.Length).IsEqualTo(8);
        await Assert.That(strict.OpenEdges.Length).IsEqualTo(8);
        await Assert.That(strict.Body.Edges.All(edge => edge.Tolerance == allowance)).IsTrue();
        await Assert.That(strict.Body.Vertices.All(vertex => vertex.Tolerance == allowance)).IsTrue();

        var construction = BrepOperations.Stitch(assembly, requested);
        await Assert.That(construction.Body.Edges.Length).IsEqualTo(7);
        await Assert.That(construction.OpenEdges.Length).IsEqualTo(6);

        var allowed = BrepOperations.StitchAtRequestedTolerance(assembly, .02);
        await Assert.That(allowed.Body.Edges.Length).IsEqualTo(7);
        await Assert.That(allowed.OpenEdges.Length).IsEqualTo(6);
        await Assert.That(allowed.Body.Edges.All(edge => edge.Tolerance >= allowance)).IsTrue();
        await Assert.That(assembly.Edges.Length).IsEqualTo(8);

        static BrepRecord WithAllowance(BrepRecord record) => record with
        {
            Vertices = [.. record.Vertices.Select(vertex => vertex with { Tolerance = allowance })],
            Edges = [.. record.Edges.Select(edge => edge with { Tolerance = allowance })],
        };
    }

    private static BrepRecord Sheet(Point3d origin, Vector3d u, Vector3d v) =>
        BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(origin, u, v), new(0, 0, 1, 1)));
}
