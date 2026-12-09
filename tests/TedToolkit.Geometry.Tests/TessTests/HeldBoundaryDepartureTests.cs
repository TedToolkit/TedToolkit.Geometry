// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class HeldBoundaryDepartureTests
{
    private const double Curvature = 1d / 64;
    private const double Shift = 1d / 16;
    private const double Reach = 3d / 16;

    /// <summary>Uses the support normal to measure held departures without moving the boundary or changing the chart triangulation.</summary>
    [Test]
    [Arguments(0.0, 0.0)]
    [Arguments(Shift, 0.0)]
    [Arguments(0.0, Shift)]
    public async Task Should_report_normal_but_not_tangential_held_departure(double dy, double dz)
    {
        var record = Sheet(dy, dz);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var options = new BrepTessellationOptions(Curvature) { RefineSurfaceInterior = true };
        var direct = BrepTessellator.TessellateAll(record, options);
        var plan = BrepTessellator.Prepare(record, options, includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        var standard = BrepTessellator.TessellateAll(Sheet(0, 0), options);
        await Assert.That(mesh.Triangles.SequenceEqual(standard.Triangles) && mesh.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(mesh.FaceRefinementLimits.SequenceEqual(direct.FaceRefinementLimits)).IsTrue();
        for (var i = 0; i < record.Vertices.Length; i++)
            await Assert.That(mesh.Vertices[mesh.TopologicalVertices[i]!.Value]).IsEqualTo(record.Vertices[i].Point);

        // The chart is (u,v,u²/64). Its normal has zero Y and a chord on the undisplaced surface
        // departs by at most 1/256. A +Z displacement is normal to the entire u=0 generator.
        if (dz == 0)
        {
            await Assert.That(mesh.FaceRefinementLimits).IsEmpty();
            return;
        }
        var report = mesh.FaceRefinementLimits.Single();
        await Assert.That(report.Face).IsEqualTo(0);
        await Assert.That(report.Reason).IsEqualTo(FaceRefinementLimitReason.FixedBoundary);
        await Assert.That(report.UnmeasuredSampleCount).IsEqualTo(0);
        await Assert.That(report.MaximumChordError).IsGreaterThanOrEqualTo(dz - 1e-12);
        await Assert.That(report.MaximumChordError).IsLessThanOrEqualTo(dz + Curvature / 4 + 1e-12);
    }

    private static BrepRecord Sheet(double dy, double dz)
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var surface = new SplineSurfaceRecord(2, 1, [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0),
            new(1, 0, Curvature), new(1, 1, Curvature)], [.. knots], [0, 0, 1, 1], []);
        Coordinate3[] loop = [new(0, dy, dz), new(1, dy, Curvature + dz), new(1, 1 + dy, Curvature + dz), new(0, 1 + dy, dz)];
        return new BrepRecord(BrepRecord.CurrentVersion,
            [.. loop.Select(point => new VertexRecord(point, null) { Tolerance = Reach })],
            [Edge(Arc(dy), 0, 1), Edge(new SegmentRecord(loop[1], loop[2]), 1, 2),
             Edge(Arc(1 + dy), 3, 2), Edge(new SegmentRecord(loop[0], loop[3]), 0, 3)],
            [new([Trim(0, false, 0, 0, 1, 0), Trim(1, false, 1, 0, 1, 1), Trim(2, true, 0, 1, 1, 1), Trim(3, true, 0, 0, 0, 1)])],
            [new(surface, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]) { Tolerance = Reach };

        SplineCurveRecord Arc(double y) => new(2, [new(0, y, dz), new(.5, y, dz), new(1, y, Curvature + dz)], [.. knots], []);
        static EdgeRecord Edge(CurveRecord curve, int start, int end) => new(curve, 0, 1, start, end, false, null) { Tolerance = Reach };
        static TrimRecord Trim(int edge, bool reversed, double a, double b, double c, double d) =>
            new(edge, null, reversed, new SplineCurve2dRecord(1, [new(a, b), new(c, d)], [0, 0, 1, 1]));
    }
}
