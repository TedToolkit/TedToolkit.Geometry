// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Scales the bilinear specimen from solidcore-tess/src/mesher/size.rs::a_flat_spline_is_planar_and_a_bent_one_is_not.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class FaceSizingControlNetPlanarityTests
{
    /// <summary>Applies the relative control-net classification to boundary sizing while retaining the authored spline.</summary>
    [Test]
    [Arguments(2e-5, 0d, true, true, false)]
    [Arguments(2e-5, 5e-14, true, true, false)]
    [Arguments(2e-5, 4e-13, true, true, true)]
    [Arguments(2e-5, 4e-13, false, true, false)]
    [Arguments(2e-5, 5e-12, true, false, true)]
    [Arguments(1d, 4e-9, true, false, false)]
    // With the native selected plane, rounding puts this nominal boundary just outside the band.
    [Arguments(1d, 5e-9, true, false, true)]
    public async Task Should_size_only_spline_faces_outside_the_native_flat_band(
        double scale, double rise, bool sizing, bool kernelFlat, bool subdivided)
    {
        var width = 4 * scale;
        var height = 3 * scale;
        Coordinate3[] points = [default, new(width, 0, 0), new(width, height, rise), new(0, height, 0)];
        var surface = new SplineSurfaceRecord(1, 1, [points[0], points[3], points[1], points[2]],
            [0, 0, 1, 1], [0, 0, 1, 1], []);
        var source = Sheet(surface, points);
        var face = BrepConverter.ToKernel(source, validateTopology: true).GetFace(new(0));
        await Assert.That(face.Plane).IsNull();
        await Assert.That(face.Surface.IsPlanar()).IsEqualTo(kernelFlat);
        var (_, du, dv) = face.Surface.EvaluateWithDerivatives(.5, .5);
        await Assert.That(du.Cross(dv).Length).IsGreaterThan(1e-9);
        await CheckBoundaryMesh(source, .05 * scale, sizing, subdivided, width, height);
    }

    /// <summary>Uses the last widest triangle in the native U-fastest order when the candidate planes have equal area.</summary>
    [Test]
    public async Task Should_resolve_a_widest_control_triangle_tie_in_the_native_order()
    {
        Coordinate3 a = default;
        Coordinate3 q = new(0, 3, 2e-9);
        Coordinate3 t = new(2, 0, 5.5e-9);
        Coordinate3 r = new(2, 3, 0);
        Coordinate3 p = new(4, 0, 2e-9);
        Coordinate3 b = new(4, 3, 0);
        var surface = new SplineSurfaceRecord(2, 1, [a, q, t, r, p, b], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], []);
        var source = Sheet(surface, [a, p, b, q], bottomControl: t, topControl: r);

        // B has radius 5. B × P and B × Q have the same length, but Q is later in the native net.
        // The whole net fits the P-plane's 5e-9 slab. Interior control T is 6.5e-9 off the Q-plane.
        var baseline = new Vector3d(4, 3, 0);
        var normalQ = baseline.Cross(new(0, 3, 2e-9));
        var normalP = baseline.Cross(new(4, 0, 2e-9));
        await Assert.That(normalQ.Length).IsEqualTo(normalP.Length);
        await Assert.That(DistanceToPlane(t, normalQ)).IsGreaterThan(5e-9);
        await Assert.That(new[] { a, q, t, r, p, b }.All(point => DistanceToPlane(point, normalP) <= 5e-9)).IsTrue();
        await CheckBoundaryMesh(source, .05, sizing: true, subdivided: true, width: 4, height: 3);

        static double DistanceToPlane(Coordinate3 point, Vector3d normal) =>
            Math.Abs(new Vector3d(point.X, point.Y, point.Z).Dot(normal)) / normal.Length;
    }

    /// <summary>Sizes from the untrimmed control net while keeping every emitted point on the modeled flat half.</summary>
    [Test]
    public async Task Should_size_a_modeled_flat_half_using_the_full_bent_control_net()
    {
        Coordinate3[] net =
        [
            new(0, 0, 0), new(0, 3, 0), new(2, 0, 0), new(2, 3, 0), new(4, 0, 0), new(4, 3, .25),
        ];
        var surface = new SplineSurfaceRecord(1, 1, [.. net], [0, 0, .5, 1, 1], [0, 0, 1, 1], []);
        var source = Sheet(surface, [net[0], net[2], net[3], net[1]], upperU: .5);
        var face = BrepConverter.ToKernel(source, validateTopology: true).GetFace(new(0));
        await Assert.That(face.NurbsForm.ActiveSurfaceBounds.Max.X).IsEqualTo(1d);
        await Assert.That(face.Surface.ActiveSurfaceBounds.Max.X).IsEqualTo(.5);
        await Assert.That(face.NurbsForm.IsPlanar()).IsFalse();
        await Assert.That(face.Surface.IsPlanar()).IsTrue();

        var mesh = await CheckBoundaryMesh(source, .05, sizing: true, subdivided: true, width: 2, height: 3);
        await Assert.That(mesh.Vertices.All(point => point.Z == 0 && point.X <= 2)).IsTrue();
    }

    private static async Task<BrepMesh> CheckBoundaryMesh(BrepRecord source, double chord, bool sizing,
        bool subdivided, double width, double height)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var extent = double.Hypot(width, height);
        var settings = new BrepTessellationOptions(chord) { UseFaceSizing = sizing };
        var mesh = BrepTessellator.TessellateAll(source, settings);
        var prepared = BrepTessellator.Prepare(source, settings, includeOpenGeometry: true).Evaluate();
        await Assert.That(mesh.Vertices.SequenceEqual(prepared.Vertices)).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(prepared.Triangles)).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(source.Edges.Length);
        await Assert.That(prepared.EdgeVertices.Length).IsEqualTo(mesh.EdgeVertices.Length);
        await Assert.That(mesh.EdgeVertices.Zip(prepared.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(mesh.EdgeSamplingLimits).IsEmpty();
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(1);

        for (var i = 0; i < mesh.EdgeVertices.Length; i++)
        {
            var edge = source.Edges[i];
            var points = mesh.EdgeVertices[i].Select(index => mesh.Vertices[index]).ToArray();
            await Assert.That(points[0]).IsEqualTo(source.Vertices[edge.StartVertex!.Value].Point);
            await Assert.That(points[^1]).IsEqualTo(source.Vertices[edge.EndVertex!.Value].Point);
            if (subdivided)
            {
                await Assert.That(points.Length).IsGreaterThan(2);
                var longest = points.Zip(points.Skip(1), Length).Max();
                await Assert.That(longest).IsLessThanOrEqualTo(.2 * extent + 1e-12 * extent);
            }
            else
            {
                await Assert.That(points.Length).IsEqualTo(2);
            }
        }

        var area = mesh.Triangles.Sum(triangle =>
        {
            var (a, b, c) = (mesh.Vertices[triangle.A], mesh.Vertices[triangle.B], mesh.Vertices[triangle.C]);
            return .5 * Math.Abs((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
        });
        await Assert.That(area).IsEqualTo(width * height).Within(1e-12 * width * height);
        return mesh;

        static double Length(Coordinate3 a, Coordinate3 b) =>
            double.Hypot(a.X - b.X, double.Hypot(a.Y - b.Y, a.Z - b.Z));
    }

    private static BrepRecord Sheet(SplineSurfaceRecord surface, Coordinate3[] points, double upperU = 1,
        Coordinate3? bottomControl = null, Coordinate3? topControl = null)
    {
        Coordinate3[] uv = [default, new(upperU, 0, 0), new(upperU, 1, 0), new(0, 1, 0)];
        var vertices = points.Select(point => new VertexRecord(point, null)).ToArray();
        var edges = new EdgeRecord[4];
        var trims = new TrimRecord[4];
        for (var i = 0; i < edges.Length; i++)
        {
            var next = (i + 1) % edges.Length;
            CurveRecord curve = i switch
            {
                0 when bottomControl is { } control => new SplineCurveRecord(2, [points[i], control, points[next]], [0, 0, 0, 1, 1, 1], []),
                2 when topControl is { } control => new SplineCurveRecord(2, [points[i], control, points[next]], [0, 0, 0, 1, 1, 1], []),
                _ => new SegmentRecord(points[i], points[next]),
            };
            edges[i] = new(curve, 0, 1, i, next, false, null);
            trims[i] = new(i, null, false, new SegmentRecord(uv[i], uv[next]));
        }
        var face = new FaceRecord(surface, [0], false, null);
        if (upperU != 1)
            face = face with { ModeledDomain = new FaceDomainRecord(0, 0, upperU, 1) };
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])],
            [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }
}