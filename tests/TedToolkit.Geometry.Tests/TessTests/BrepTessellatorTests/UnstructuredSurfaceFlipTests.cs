// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/tests.rs::triangles_standing_across_a_curved_sheet_are_flipped_along_it.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;
using Side = TedToolkit.Geometry.Tess.PlanarTriangulation.Side;
using Triangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class UnstructuredSurfaceFlipTests
{
    private const double Chord = 1;

    /// <summary>Uses the ruling diagonal when it improves the facet directions and chord error without inserting a point.</summary>
    [Test]
    [Arguments(320d, 1d, false, true, true, .5625)]
    [Arguments(320d, 1d, true, true, true, .5625)]
    [Arguments(320d, .03125, false, false, false, .0703125)]
    [Arguments(32d, 1d, false, true, false, .5625)]
    public async Task Should_select_a_regular_diagonal_while_retaining_all_fixed_edges(double length, double bend,
        bool unrestrictedFacetAngle, bool alongRuling, bool reachedPointBudget, double expectedSag)
    {
        var record = Sheet(length, bend, out var corners, out var held);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var options = new BrepTessellationOptions(Chord, facetAngleRadians: unrestrictedFacetAngle ? Math.PI : null)
        {
            RefineSurfaceInterior = true,
            MaximumInteriorPointsPerFace = 0,
        };
        var direct = BrepTessellator.TessellateAll(record, options);
        var plan = BrepTessellator.Prepare(record, options, includeOpenGeometry: true);
        var mesh = plan.Evaluate();

        await Assert.That(mesh.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(4);
        await Assert.That(mesh.EdgeVertices.Zip(direct.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(plan.FixedVertexCount).IsEqualTo(4);
        await Assert.That(mesh.Vertices.Length).IsEqualTo(4);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.FaceRefinementLimits.SequenceEqual(direct.FaceRefinementLimits)).IsTrue();
        await Assert.That(mesh.FaceRefinementLimits.Length).IsEqualTo(reachedPointBudget ? 1 : 0);
        if (reachedPointBudget)
        {
            var report = mesh.FaceRefinementLimits.Single();
            await Assert.That(report.Face).IsEqualTo(0);
            await Assert.That(report.Reason).IsEqualTo(FaceRefinementLimitReason.PointBudget);
            await Assert.That(report.ChordTolerance.GetValueOrDefault()).IsEqualTo(Chord);
            await Assert.That(report.MaximumChordError).IsEqualTo(expectedSag).Within(1e-10);
            await Assert.That(report.MaximumCriterionRatio).IsEqualTo(expectedSag / Chord).Within(1e-10);
            await Assert.That(report.UnmeasuredSampleCount).IsEqualTo(0);
            await Assert.That(report.IsWithinChordTolerance == true).IsTrue();
        }

        var vertices = mesh.TopologicalVertices.Select(i => i.GetValueOrDefault(-1)).ToArray();
        await Assert.That(vertices.Length).IsEqualTo(4);
        await Assert.That(vertices.All(i => i >= 0 && i < mesh.Vertices.Length)).IsTrue();
        await Assert.That(vertices.Select(i => mesh.Vertices[i]).SequenceEqual(held)).IsTrue();
        var sides = new Dictionary<Side, int>();
        var sag = 0d;
        var tilt = 0d;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var t = mesh.Triangles[i];
            var (a, b, c) = plan.GetCornerParameters(i);
            await Assert.That(t.Face).IsEqualTo(0);
            await Assert.That(a).IsEqualTo(corners[Array.IndexOf(vertices, t.A)]);
            await Assert.That(b).IsEqualTo(corners[Array.IndexOf(vertices, t.B)]);
            await Assert.That(c).IsEqualTo(corners[Array.IndexOf(vertices, t.C)]);
            var uv = new Point2d((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3);
            var pa = mesh.Vertices[t.A];
            var pb = mesh.Vertices[t.B];
            var pc = mesh.Vertices[t.C];
            var surface = SurfaceNormal(uv, bend);
            var facet = Point(pb).OffsetFrom(Point(pa)).Cross(Point(pc).OffsetFrom(Point(pa)));
            var winding = (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);
            await Assert.That(facet.Dot(surface) * winding).IsGreaterThan(0d);
            tilt = Math.Max(tilt, Math.Acos(Math.Clamp(Math.Abs(facet.Dot(surface)) / facet.Length, 0, 1)));
            var centroid = new Point3d((pa.X + pb.X + pc.X) / 3, (pa.Y + pb.Y + pc.Y) / 3, (pa.Z + pb.Z + pc.Z) / 3);
            sag = Math.Max(sag, Point(Lift(uv, length, bend)).OffsetFrom(centroid).Length);
            CheckSide(t.A, t.B, a, b);
            CheckSide(t.B, t.C, b, c);
            CheckSide(t.C, t.A, c, a);
        }
        for (var i = 0; i < vertices.Length; i++)
        {
            var next = vertices[(i + 1) % vertices.Length];
            await Assert.That(mesh.EdgeVertices[i].SequenceEqual(new[] { vertices[i], next })).IsTrue();
            await Assert.That(sides.GetValueOrDefault(Side.Of(vertices[i], next))).IsEqualTo(1);
        }
        await Assert.That(sides.GetValueOrDefault(Side.Of(vertices[0], vertices[2]))).IsEqualTo(alongRuling ? 0 : 2);
        await Assert.That(sides.GetValueOrDefault(Side.Of(vertices[1], vertices[3]))).IsEqualTo(alongRuling ? 2 : 0);
        await Assert.That(sag).IsEqualTo(expectedSag).Within(1e-10);
        await Assert.That(tilt).IsLessThan((alongRuling ? 6 : 1) * Math.PI / 180);

        void CheckSide(int a, int b, Point2d from, Point2d to)
        {
            var key = Side.Of(a, b);
            sides[key] = sides.GetValueOrDefault(key) + 1;
            var midpoint = new Point2d((from.X + to.X) / 2, (from.Y + to.Y) / 2);
            var chord = Point(mesh.Vertices[a]).Midpoint(Point(mesh.Vertices[b]));
            sag = Math.Max(sag, Point(Lift(midpoint, length, bend)).OffsetFrom(chord).Length);
        }
    }

    /// <summary>Keeps a two-sided chart constraint even when replacing it would lower the measured sag.</summary>
    [Test]
    public async Task Should_keep_a_constrained_interior_side()
    {
        var chart = Corners().ToList();
        var points = chart.Select(p => Point(Lift(p, 320, 1))).ToList();
        Triangle[] initial = [new(0, 1, 2), new(0, 2, 3)];
        var sag = new StructuredMeshSag(p => new(Point(Lift(p, 320, 1)), SurfaceNormal(p, 1)), static (_, _) => false);

        var free = sag.TryFlipRegular(chart, points, initial, Chord, static _ => false);
        var constrained = sag.TryFlipRegular(chart, points, initial, Chord, side => side == Side.Of(0, 2));

        await Assert.That(free).IsNotNull();
        await Assert.That(constrained).IsNull();
        await Assert.That(initial.SequenceEqual(new Triangle[] { new(0, 1, 2), new(0, 2, 3) })).IsTrue();
    }

    private static BrepRecord Sheet(double length, double bend, out Point2d[] chart, out Coordinate3[] held)
    {
        chart = Corners();
        held = chart.Select(p => Lift(p, length, bend)).ToArray();
        List<EdgeRecord> edges = [];
        List<TrimRecord> trims = [];
        for (var i = 0; i < chart.Length; i++)
        {
            var next = (i + 1) % chart.Length;
            var (a, b) = (chart[i], chart[next]);
            var (p, q) = (held[i], held[next]);
            var mid = Lift(new((a.X + b.X) / 2, (a.Y + b.Y) / 2), length, bend);
            var h = new Coordinate3(mid.X, mid.Y, 2 * mid.Z - (p.Z + q.Z) / 2);
            edges.Add(new(new SplineCurveRecord(2, [p, h, q], [0, 0, 0, 1, 1, 1], []), 0, 1, i, next, false, null));
            trims.Add(new(i, null, false, new SplineCurve2dRecord(1, [new(a.X, a.Y), new(b.X, b.Y)], [0, 0, 1, 1])));
        }
        // Stretch the ruling so metric CDT chooses the cross-curve side in the predecessor.
        var surface = new SplineSurfaceRecord(2, 1,
            [new(-10, 0, 4 * bend), new(-10, length, 4 * bend), new(0, 0, -4 * bend),
             new(0, length, -4 * bend), new(10, 0, 4 * bend), new(10, length, 4 * bend)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], []);
        return new(BrepRecord.CurrentVersion, [.. held.Select(p => new VertexRecord(p, null))], [.. edges], [new([.. trims])],
            [new(surface, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static Point2d[] Corners() => [new(.125, .5), new(.5, .46875), new(.875, .5), new(.5, .53125)];

    private static Coordinate3 Lift(Point2d p, double length, double bend) =>
        new(20 * p.X - 10, length * p.Y, 16 * bend * (p.X - .5) * (p.X - .5));

    private static Point3d Point(Coordinate3 p) => new(p.X, p.Y, p.Z);

    private static Vector3d SurfaceNormal(Point2d p, double bend)
    {
        var normal = new Vector3d(-32 * bend * (p.X - .5), 0, 20);
        return normal.Divide(normal.Length);
    }
}
