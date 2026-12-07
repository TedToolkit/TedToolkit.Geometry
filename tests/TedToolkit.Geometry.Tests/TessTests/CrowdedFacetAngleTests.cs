// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the crowded-face rule in solidcore-tess/src/mesher/mod.rs with exact rational circular holes.

using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class CrowdedFacetAngleTests
{
    private const double PlateSide = 14;
    private const double ChordTolerance = .001;

    /// <summary>Checks the crowded-face threshold, retained chord and side limits, and shared sample incidence.</summary>
    [Test]
    [Arguments(7, false, 1)]
    [Arguments(9, false, 1)]
    [Arguments(9, true, 3)]
    public async Task Should_relax_the_angle_only_when_the_face_has_too_many_boundary_spans(
        int holes, bool fillOneHole, int planningDegree)
    {
        var record = CreatePlate(holes, fillOneHole);
        double? maximumLength = fillOneHole ? .04 : null;
        var settings = new BrepTessellationOptions(ChordTolerance, Math.PI / 180, maximumLength)
        {
            MaximumPlanningDegreeOfParallelism = planningDegree,
        };

        var mesh = BrepTessellator.TessellateAll(record, settings);
        var expectedSpans = holes == 7 ? 128 : 64;
        var incidence = TriangleSides(mesh);
        var maximumSag = 0d;
        var longest = 0d;
        var hasExpectedIncidence = true;
        var hasExpectedCounts = true;
        for (var edge = 0; edge < mesh.EdgeVertices.Length; edge++)
        {
            var nodes = mesh.EdgeVertices[edge];
            var curved = edge >= 4;
            var shared = fillOneHole && edge is >= 4 and < 8;
            var expected = shared ? (2, 3) : (1, 1);
            if (curved)
                hasExpectedCounts &= nodes.Length == expectedSpans + 1;
            for (var i = 1; i < nodes.Length; i++)
            {
                var a = nodes[i - 1];
                var b = nodes[i];
                hasExpectedIncidence &= incidence.GetValueOrDefault(Side(a, b)) == expected;
                var p = mesh.Vertices[a];
                var q = mesh.Vertices[b];
                var length = double.Hypot(q.X - p.X, q.Y - p.Y);
                longest = Math.Max(longest, length);
                if (curved)
                {
                    // On the exact unit circle the whole chord's sag is attained at its midpoint.
                    var halfSquared = length * length * .25;
                    maximumSag = Math.Max(maximumSag, halfSquared / (1 + Math.Sqrt(1 - halfSquared)));
                }
            }
        }

        await Assert.That(hasExpectedCounts).IsTrue();
        await Assert.That(hasExpectedIncidence).IsTrue();
        await Assert.That(maximumSag).IsGreaterThan(0);
        await Assert.That(maximumSag).IsLessThanOrEqualTo(ChordTolerance);
        if (maximumLength.HasValue)
            await Assert.That(longest).IsLessThanOrEqualTo(maximumLength.Value + 1e-12);
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
        var measure = HollowCylinderTests.MeasureMesh(mesh);
        var openHoles = holes - (fillOneHole ? 1 : 0);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);
        await Assert.That(measure.Euler).IsEqualTo(1 - openHoles);
        await Assert.That(measure.OpenEdges).IsEqualTo(mesh.EdgeVertices.Take(4).Sum(nodes => nodes.Length - 1) +
            openHoles * 4 * expectedSpans);
        var exactArea = PlateSide * PlateSide - openHoles * Math.PI;
        var errorAllowance = openHoles * Math.PI * maximumSag * (2 - maximumSag);
        await Assert.That(measure.Area).IsGreaterThanOrEqualTo(exactArea - 1e-10);
        await Assert.That(measure.Area).IsLessThanOrEqualTo(exactArea + errorAllowance + 1e-10);
        await Assert.That(mesh.Triangles.SelectMany(t => new[] { t.A, t.B, t.C }).Distinct().Count()).IsEqualTo(mesh.Vertices.Length);
    }

    /// <summary>Checks shared circular samples and indexed refusals through the direct and prepared available meshes.</summary>
    [Test]
    [Arguments(7, false, false)]
    [Arguments(9, false, true)]
    [Arguments(9, true, false)]
    public async Task Should_keep_available_shared_faces_when_crowded_edge_sampling_relaxes(int holes, bool refusedOuterEdge,
        bool independentRefusal)
    {
        var maximumLength = holes == 7 ? .15 : .04;
        var record = CreatePlate(holes, fillOneHole: true, addIndependentRefusal: independentRefusal);
        if (refusedOuterEdge)
        {
            var edge = record.Edges[0];
            // Finite homogeneous controls represent both authored endpoints, but the midpoint has zero weight.
            record = record with
            {
                Edges = record.Edges.SetItem(0, edge with
                {
                    Curve = new HomogeneousSplineCurveRecord(1, [new(default, 1), new(new(-PlateSide, 0, 0), -1)], [0, 0, 1, 1]),
                }),
            };
            record.ValidateStructure();
        }

        var mesh = BrepTessellator.TessellateAvailable(record, Options(1));
        var prepared = BrepTessellator.PrepareAvailable(record, Options(3)).Evaluate();
        var sameTopology = mesh.Triangles.SequenceEqual(prepared.Triangles) &&
            mesh.TopologicalVertices.SequenceEqual(prepared.TopologicalVertices) &&
            mesh.EdgeVertices.Length == prepared.EdgeVertices.Length &&
            mesh.EdgeVertices.Zip(prepared.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same) &&
            mesh.EdgeFaces.Length == prepared.EdgeFaces.Length &&
            mesh.EdgeFaces.Zip(prepared.EdgeFaces, (a, b) => a.SequenceEqual(b)).All(same => same);
        await Assert.That(sameTopology).IsTrue();
        await Assert.That(mesh.Vertices.SequenceEqual(prepared.Vertices)).IsTrue();
        await Assert.That(mesh.CornerNormals.SequenceEqual(prepared.CornerNormals)).IsTrue();
        await Assert.That(mesh.EdgeSamplingLimits.SequenceEqual(prepared.EdgeSamplingLimits)).IsTrue();
        await Assert.That(mesh.UnmeshedFaces.SequenceEqual(prepared.UnmeshedFaces)).IsTrue();
        await Assert.That(mesh.UnsampledEdges.SequenceEqual(prepared.UnsampledEdges)).IsTrue();

        if (refusedOuterEdge)
        {
            var refusal = mesh.UnmeshedFaces.Single();
            await Assert.That((refusal.Face, refusal.Edge)).IsEqualTo((0, (int?)0));
            await Assert.That(mesh.EdgeVertices[0].IsEmpty).IsTrue();
            await Assert.That(mesh.EdgeFaces[0].SequenceEqual([0])).IsTrue();
            await Assert.That(mesh.Triangles.All(triangle => triangle.Face == 1)).IsTrue();
        }
        else if (independentRefusal)
        {
            var refusal = mesh.UnmeshedFaces.Single();
            await Assert.That(refusal.Face).IsEqualTo(2);
            await Assert.That(refusal.Reason.Contains("no authored surface chart", StringComparison.Ordinal)).IsTrue();
            await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).Distinct().Order().SequenceEqual([0, 1])).IsTrue();
        }
        else
            await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();

        await Assert.That(mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
        var expectedSpans = holes == 7 ? 128 : 64;
        var sideUses = TriangleSides(mesh);
        var maximumSag = 0d;
        var valid = true;
        for (var edgeIndex = 4; edgeIndex < 8; edgeIndex++)
        {
            var samples = mesh.EdgeVertices[edgeIndex];
            var edge = record.Edges[edgeIndex];
            valid &= samples.Length == expectedSpans + 1 && mesh.EdgeFaces[edgeIndex].Order().SequenceEqual([0, 1]);
            valid &= samples[0] == mesh.TopologicalVertices[edge.StartVertex!.Value] &&
                samples[^1] == mesh.TopologicalVertices[edge.EndVertex!.Value];
            for (var i = 1; i < samples.Length; i++)
            {
                var a = samples[i - 1];
                var b = samples[i];
                valid &= sideUses.GetValueOrDefault(Side(a, b)) == (refusedOuterEdge ? (1, 2) : (2, 3));
                var p = mesh.Vertices[a];
                var q = mesh.Vertices[b];
                var length = double.Hypot(q.X - p.X, q.Y - p.Y);
                valid &= length <= maximumLength + 1e-12;
                var halfSquared = length * length * .25;
                maximumSag = Math.Max(maximumSag, halfSquared / (1 + Math.Sqrt(1 - halfSquared)));
            }
        }

        await Assert.That(valid).IsTrue();
        await Assert.That(maximumSag).IsGreaterThan(0);
        await Assert.That(maximumSag).IsLessThanOrEqualTo(ChordTolerance);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        if (refusedOuterEdge)
        {
            var disk = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(disk.InvalidEdges).IsEqualTo(0);
            await Assert.That(disk.OpenEdges).IsEqualTo(4 * expectedSpans);
            await Assert.That(disk.Area).IsGreaterThanOrEqualTo(Math.PI * (1 - maximumSag) * (1 - maximumSag) - 1e-12);
            await Assert.That(disk.Area).IsLessThanOrEqualTo(Math.PI + 1e-12);
        }

        BrepTessellationOptions Options(int degree) => new(ChordTolerance, Math.PI / 180, maximumLength)
        {
            IncludeCornerNormals = true,
            MaximumPlanningDegreeOfParallelism = degree,
        };
    }

    private static Dictionary<(int, int), (int Count, int FaceMask)> TriangleSides(BrepMesh mesh)
    {
        var sides = new Dictionary<(int, int), (int Count, int FaceMask)>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        return sides;

        void Add(int a, int b, int face)
        {
            var side = Side(a, b);
            var (count, mask) = sides.GetValueOrDefault(side);
            sides[side] = (count + 1, mask | (1 << face));
        }
    }

    private static (int, int) Side(int a, int b) => (Math.Min(a, b), Math.Max(a, b));

    private static BrepRecord CreatePlate(int holes, bool fillOneHole, bool addIndependentRefusal = false)
    {
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        Coordinate3[] corners = [default, new(PlateSide, 0, 0), new(PlateSide, PlateSide, 0), new(0, PlateSide, 0)];
        var vertices = corners.Select(point => new VertexRecord(point, null)).ToList();
        var edges = new List<EdgeRecord>();
        var outer = new TrimRecord[4];
        for (var i = 0; i < outer.Length; i++)
        {
            var next = (i + 1) % outer.Length;
            var a = corners[i];
            var b = corners[next];
            edges.Add(new(new SegmentRecord(a, b), 0, 1, i, next, false, null));
            outer[i] = new(i, null, false, new SplineCurve2dRecord(1, [new(a.X, a.Y), new(b.X, b.Y)], [0, 0, 1, 1]));
        }

        var loops = new List<LoopRecord> { new([.. outer]) };
        for (var hole = 0; hole < holes; hole++)
        {
            var x = 3 + 4 * (hole % 3);
            var y = 3 + 4 * (hole / 3);
            Coordinate3[] ring = [new(x + 1, y, 0), new(x, y - 1, 0), new(x - 1, y, 0), new(x, y + 1, 0)];
            var firstVertex = vertices.Count;
            vertices.AddRange(ring.Select(point => new VertexRecord(point, null)));
            var trims = new TrimRecord[4];
            for (var i = 0; i < trims.Length; i++)
            {
                var next = (i + 1) % trims.Length;
                var a = ring[i];
                var b = ring[next];
                var corner = new Coordinate3(a.X + b.X - x, a.Y + b.Y - y, 0);
                var spline = new SplineCurveRecord(2, [a, corner, b], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
                var weight = spline.Weights[1];
                var parameters = new HomogeneousSplineCurve2dRecord(2,
                    [new(new(a.X, a.Y), 1), new(new(corner.X * weight, corner.Y * weight), weight), new(new(b.X, b.Y), 1)],
                    spline.Knots);
                trims[i] = new(edges.Count, null, false, parameters);
                edges.Add(new(spline, 0, 1, firstVertex + i, firstVertex + next, false, null));
            }
            loops.Add(new([.. trims]));
        }

        var faces = new List<FaceRecord>
        {
            FaceRecord.FromPlane(plane, new(0, 0, PlateSide, PlateSide), [.. Enumerable.Range(0, loops.Count)]),
        };
        if (fillOneHole)
        {
            var diskLoop = loops.Count;
            loops.Add(new([.. loops[1].Trims.Reverse().Select(trim => trim with { IsReversed = true })]));
            faces.Add(FaceRecord.FromPlane(plane, new(2, 2, 4, 4), [diskLoop]));
        }

        if (addIndependentRefusal)
        {
            var firstVertex = vertices.Count;
            Coordinate3[] detached = [new(20, 0, 0), new(21, 0, 0), new(20, 1, 0)];
            vertices.AddRange(detached.Select(point => new VertexRecord(point, null)));
            var trims = new TrimRecord[detached.Length];
            for (var i = 0; i < trims.Length; i++)
            {
                var next = (i + 1) % trims.Length;
                var a = detached[i];
                var b = detached[next];
                trims[i] = new(edges.Count, null, false, new SplineCurve2dRecord(1, [new(a.X, a.Y), new(b.X, b.Y)], [0, 0, 1, 1]));
                edges.Add(new(new SegmentRecord(a, b), 0, 1, firstVertex + i, firstVertex + next, false, null));
            }
            faces.Add(FaceRecord.FromPlane(plane, new(20, 0, 21, 1), [loops.Count]));
            loops.Add(new([.. trims]));
        }

        var plateFaceCount = addIndependentRefusal ? faces.Count - 1 : faces.Count;
        var plateShell = new ShellRecord([.. Enumerable.Range(0, plateFaceCount).Select(i => new FaceUseRecord(i, false))], []);
        ShellRecord[] shells = addIndependentRefusal ? [plateShell, new([new(plateFaceCount, false)], [])] : [plateShell];
        var exterior = new RegionRecord(true, false, [.. Enumerable.Range(0, shells.Length).Select(i => new ShellUseRecord(i, false))]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], [.. faces],
            [.. shells], [exterior]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return addIndependentRefusal
            ? record with { Faces = record.Faces.SetItem(record.Faces.Length - 1, record.Faces[^1] with { Plane = null }) }
            : record;
    }
}
