// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the affine face 69 from the pinned rig_tapered_text_cut_over_block_edge.json.gz.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AffineBoundarySupportTests
{
    private const double Width = 0.022171753016323237;
    private const double Height = 1.0038198375433476;
    private const double Overshoot = 0.022171753016330342;
    private const double ModelSize = 115.32996141506337;

    /// <summary>Refines the authored affine side at its original UVs and preserves all fixed boundary spans.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_mesh_the_native_affine_side_with_its_authored_boundary(bool overshootsPatch)
    {
        var record = ReadSide(overshootsPatch, useBoundedSpline: false);
        var specification = new BrepMeshSpecification(MeshTolerance.ForExportSize(ModelSize).Chord);
        var plan = BrepTessellator.PrepareQualityMesh(record, specification, ModelSize);
        var mesh = plan.Evaluate();
        var direct = BrepTessellator.CreateMesh(record, specification, ModelSize);
        await Assert.That(mesh.Triangles.IsEmpty).IsFalse();
        await Assert.That(mesh.UnmeshedFaces.IsEmpty && mesh.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(Width * Height).Within(1e-11);
        await Assert.That(mesh.Vertices.SequenceEqual(direct.Vertices) && mesh.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        for (var i = 0; i < record.Vertices.Length; i++)
            await Assert.That(mesh.Vertices[mesh.TopologicalVertices[i]!.Value]).IsEqualTo(record.Vertices[i].Point);

        var maximumU = double.NegativeInfinity;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var (a, b, c) = plan.GetCornerParameters(i);
            maximumU = Math.Max(maximumU, Math.Max(a.X, Math.Max(b.X, c.X)));
        }
        if (overshootsPatch)
            await Assert.That(maximumU).IsGreaterThan(Width);
        foreach (var stations in mesh.EdgeVertices)
            for (var i = 1; i < stations.Length; i++)
                await Assert.That(mesh.Triangles.Count(t => Has(t, stations[i - 1]) && Has(t, stations[i]))).IsEqualTo(1);

        static bool Has(MeshTriangle t, int vertex) => t.A == vertex || t.B == vertex || t.C == vertex;
    }

    /// <summary>The same UVs remain unavailable when the carrier is a finite spline, without an authored affine plane.</summary>
    [Test]
    public async Task Should_keep_the_finite_spline_parameter_guard()
    {
        var record = ReadSide(overshootsPatch: true, useBoundedSpline: true);
        var specification = new BrepMeshSpecification(MeshTolerance.ForExportSize(ModelSize).Chord);
        await Assert.That(() => BrepTessellator.PrepareQualityMesh(record, specification, ModelSize)).Throws<ArgumentException>();
    }

    /// <summary>Refuses an out-of-patch affine polygon whose translated UVs do not lift to the unchanged held edges.</summary>
    [Test]
    public async Task Should_refuse_translated_affine_trims_with_unchanged_shared_edges()
    {
        var record = ReadSide(overshootsPatch: true, useBoundedSpline: false, chartShift: 10);
        var specification = new BrepMeshSpecification(MeshTolerance.ForExportSize(ModelSize).Chord);
        await Assert.That(() => BrepTessellator.PrepareQualityMesh(record, specification, ModelSize))
            .Throws<ArgumentException>().WithMessageMatching("*do not lift to its held edge samples*");
        await Assert.That(() => BrepTessellator.CreateMesh(record, specification, ModelSize))
            .Throws<ArgumentException>().WithMessageMatching("*do not lift to its held edge samples*");
    }

    private static BrepRecord ReadSide(bool overshootsPatch, bool useBoundedSpline, double chartShift = 0)
    {
        // Native edge order 508, 534, 291, 535. The e291 held vertices differ from its spatial line by a few ulps.
        Coordinate3[] points =
        [
            new(19.735862313697655, 24.684981173237738, 39), new(19.713690560681332, 24.684981173237738, 39),
            new(19.713690560681332, 24.772469836763662, 40), new(19.735862313697655, 24.772469836763662, 40),
        ];
        const double zone = 1e-5;
        var lowerU = overshootsPatch ? 3.552713678800501e-15 : 0;
        var upperU = overshootsPatch ? Overshoot : Width;
        var u = new Coordinate3(-1, 0, 0);
        var v = new Coordinate3(0, 0.08715574274765861, 0.9961946980917455);
        var domain = new FaceDomainRecord(0, 0, Width, Height);
        var plane = FaceRecord.FromPlane(new PlaneSurfaceRecord(points[0], u, v), domain, [0]);
        if (useBoundedSpline)
        {
            var affine = new PlanarSurface3d(new(points[0].X, points[0].Y, points[0].Z), new(u.X, u.Y, u.Z), new(v.X, v.Y, v.Z));
            var support = (SplineSurfaceRecord)SurfaceConverter.ToRecord(affine.CreatePatch(new(0, 0, Width, Height)));
            plane = new(support, [0], false, null);
        }
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [.. points.Select(point => new VertexRecord(point, null) { Tolerance = zone })],
            [Edge(0, 1), Edge(1, 2), new(new SegmentRecord(new(19.735862313697652, 24.772469836763662, 40),
                new(19.713690560681325, 24.772469836763662, 40)), 0, 1, 3, 2, false, null) { Tolerance = zone }, Edge(0, 3)],
            [new([Trim(0, false, new(0, 0), new(Width, 0)), Trim(1, false, new(Width, 0), new(Width, Height)),
                Trim(2, true, new(lowerU, Height), new(upperU, Height)), Trim(3, true, new(0, 0), new(0, Height))])],
            [plane], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]) { Tolerance = zone };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        EdgeRecord Edge(int a, int b) => new(new SplineCurveRecord(1, [points[a], points[b]], [0, 0, 1, 1], []),
            0, 1, a, b, false, null) { Tolerance = zone };

        TrimRecord Trim(int edge, bool reversed, Coordinate2 a, Coordinate2 b) => new(edge, null, reversed,
            new SplineCurve2dRecord(1, [a with { X = a.X + chartShift }, b with { X = b.X + chartShift }], [0, 0, 1, 1]));
    }
}
