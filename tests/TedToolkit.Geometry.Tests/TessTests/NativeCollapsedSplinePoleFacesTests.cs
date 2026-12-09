// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NativeCollapsedSplinePoleFacesTests
{
    private const double Length = 10;
    private const double Zone = 1e-7;

    /// <summary>Retains both native faces and their shared edge while evaluating each face's collapsed spline pole.</summary>
    [Test]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_keep_native_paired_pole_faces_and_use_their_order_specific_normals(int degree)
    {
        var record = ReadNativePair(degree);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Loops.Select(loop => loop.Trims.Single(trim => trim.Edge is null).SingularVertex)
            .SequenceEqual([0, 0])).IsTrue();
        var display = MeshTolerance.ForDisplaySize(Length * Math.Sqrt(3));
        var options = new BrepTessellationOptions(display.Chord, display.FacetAngleRadians)
        {
            IncludeCornerNormals = true,
            UseFaceSizing = true,
            UseStructuredFaceGrids = true,
        };
        var direct = BrepTessellator.TessellateAll(record, options);
        var plan = BrepTessellator.Prepare(record, options, includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        await Assert.That(mesh.UnmeshedFaces).IsEmpty();
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(2);
        await Assert.That(mesh.Triangles.SequenceEqual(plan.Triangles) && mesh.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(mesh.Vertices.SequenceEqual(direct.Vertices) && mesh.CornerNormals.SequenceEqual(direct.CornerNormals)).IsTrue();
        await Assert.That(mesh.EdgeFaces[0].Order().SequenceEqual([0, 1])).IsTrue();

        var pole = mesh.TopologicalVertices[0]!.Value;
        await Assert.That(mesh.Vertices[pole]).IsEqualTo(new Coordinate3(0, 0, 0));
        var seam = mesh.EdgeVertices[0];
        await Assert.That(seam.Length).IsGreaterThan(2);
        await Assert.That(seam[0]).IsEqualTo(pole);
        var allSides = mesh.Triangles.SelectMany(t => new[]
        {
            (t.Face, From: t.A, To: t.B), (t.Face, From: t.B, To: t.C), (t.Face, From: t.C, To: t.A),
        }).ToLookup(x => (Math.Min(x.From, x.To), Math.Max(x.From, x.To)));
        for (var i = 1; i < seam.Length; i++)
        {
            var a = seam[i - 1];
            var b = seam[i];
            var uses = allSides[(Math.Min(a, b), Math.Max(a, b))].OrderBy(x => x.Face).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses[0].Face == 0 && uses[1].Face == 1 &&
                uses[0].From == uses[1].To && uses[0].To == uses[1].From).IsTrue();
            var point = mesh.Vertices[b];
            await Assert.That(point.Y).IsEqualTo(0d);
            await Assert.That(point.X).IsEqualTo(Length * Math.Pow(point.Z / Length, degree)).Within(1e-12);
        }

        var named = mesh.PoleNormalFallbacks.Select(report => report.Face).Order().ToArray();
        int[] expected = degree == 4 ? [0, 1] : [];
        await Assert.That(named.SequenceEqual(expected)).IsTrue();
        for (var face = 0; face < 2; face++)
        {
            var sum = default(Vector3d);
            var poleNormals = new List<Vector3d?>();
            for (var i = 0; i < mesh.Triangles.Length; i++)
            {
                var t = mesh.Triangles[i];
                if (t.Face != face || t.A != pole && t.B != pole && t.C != pole)
                    continue;
                var (a, b, c) = (mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C]);
                sum = sum.Add(new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z).Cross(new(c.X - a.X, c.Y - a.Y, c.Z - a.Z)));
                var n = mesh.CornerNormals[i];
                poleNormals.Add(t.A == pole ? n.A : t.B == pole ? n.B : n.C);
            }
            await Assert.That(poleNormals.Count).IsGreaterThan(0);
            Vector3d natural = new(-1, 0, 0);
            if (degree == 4)
            {
                var report = mesh.PoleNormalFallbacks.Single(item => item.Face == face);
                await Assert.That(report.Vertex).IsEqualTo(pole);
                await Assert.That(report.Resolved).IsTrue();
                await Assert.That(report.Reason).IsEqualTo(PoleNormalFallbackReason.IndeterminateLimit);
                await Assert.That(report.Parameters.Length).IsGreaterThan(0);
                await Assert.That(report.Parameters.All(q => q.X == 0 && q.Y >= 0 && q.Y <= 1)).IsTrue();
                await Assert.That(sum.TryNormalizeDirection(out var mean)).IsTrue();
                await Assert.That(mean.Dot(natural)).IsGreaterThan(Math.Cos(Math.PI / 18));
                natural = mean;
            }

            foreach (var actual in poleNormals)
            {
                await Assert.That(actual.HasValue).IsTrue();
                await Assert.That(actual.GetValueOrDefault().Subtract(natural).Length).IsLessThan(1e-12);
            }
        }
    }

    private static BrepRecord ReadNativePair(int degree)
    {
        // Direct transcription of solidcore-tess/tests/pole_faces/mod.rs::patches(n).
        double[][] points = [[0, 0, 0], [Length, 0, Length], [Length, Length, Length], [Length, -Length, Length]];
        var knots = Enumerable.Repeat(0d, degree + 1).Concat(Enumerable.Repeat(1d, degree + 1)).ToArray();
        var raw = new
        {
            version = 4,
            tolerance = 1e-6,
            vertices = points.Select(point => new { point, tolerance = Zone }).ToArray(),
            edges = new[]
            {
                Edge(Meridian(0), [0, 1], Radial(0, 0, false), Radial(1, 2, true)),
                Edge(Line(1, 2), [1, 2], Radial(0, 1, false)),
                Edge(Meridian(1), [0, 2], Radial(0, 2, true)),
                Edge(Meridian(-1), [0, 3], Radial(1, 0, false)),
                Edge(Line(3, 1), [3, 1], Radial(1, 1, false)),
            },
            faces = new[]
            {
                Face(0, Trim(0, true, [0, 0], [1, 0]), Trim(1, true, [1, 0], [1, 1]), Trim(2, false, [0, 1], [1, 1])),
                Face(-1, Trim(3, true, [0, 0], [1, 0]), Trim(4, true, [1, 0], [1, 1]), Trim(0, false, [0, 1], [1, 1])),
            },
            shells = new[] { new { kind = "faces", faces = new[] { new { face = 0, forward = true }, new { face = 1, forward = true } }, wires = Array.Empty<int>() } },
            regions = new[] { new { shells = new[] { 0 }, @void = false } },
        };
        return BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(raw));

        object Meridian(int y) => new
        {
            kind = "spline", knots,
            points = Enumerable.Range(0, degree + 1).Select(i => i == degree ? new[] { Length, Length * y, Length } : new[] { 0, 0, Length * i / degree }).ToArray(),
        };
        object Line(int a, int b) => new { kind = "line", start = points[a], end = points[b] };
        object Face(int y, params object[] uses) => new
        {
            surface = new
            {
                kind = "spline", u_knots = knots, v_knots = new double[] { 0, 0, 1, 1 },
                points = Enumerable.Range(0, degree + 1).Select(i => Enumerable.Range(0, 2).Select(j =>
                    new[] { i == degree ? Length : 0, i == degree ? Length * (j + y) : 0, Length * (i / (double)degree) }).ToArray()).ToArray(),
            },
            domain = new[] { new double[] { 0, 1 }, new double[] { 0, 1 } },
            loops = new[] { new { kind = "edges", edges = uses } },
        };
        static object Edge(object curve, int[] vertices, params object[] uses) => new { curve, interval = new double[] { 0, 1 }, tolerance = Zone, uses, vertices };
        static object Radial(int face, int position, bool upper) => new { face, @loop = 0, position, upper };
        static object Trim(int edge, bool forward, double[] a, double[] b) => new
        {
            edge, forward, pcurve = new { kind = "spline", knots = new double[] { 0, 0, 1, 1 }, points = new[] { a, b } },
        };
    }
}
