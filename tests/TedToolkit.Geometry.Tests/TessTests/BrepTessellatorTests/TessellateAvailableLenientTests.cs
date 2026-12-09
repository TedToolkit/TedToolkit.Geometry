// Adapts the authored regression in solidcore-tess/src/mesher/tests.rs::a_face_crossing_itself. See NOTICE.

using System.Numerics;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class TessellateAvailableLenientTests
{
    private const double Chord = .05;
    private const int StationsPerSide = 8;
    private const int FaceStationCount = 48;
    private static readonly double[] SurfaceKnots = [0, 0, 0, 1, 1, 1];
    private static readonly int[] DegreeFourBinomial = [1, 4, 6, 4, 1];

    /// <summary>Retains usable surface triangles and the original crossing refusal without changing the fixed edge stations.</summary>
    [Test]
    [Arguments(0, true)]
    [Arguments(512, true)]
    [Arguments(512, false)]
    public async Task Should_recover_crossing_face_in_an_available_mesh(int interiorBudget, bool refineInterior)
    {
        var source = MakeRecord(Corners(crosses: true));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var baseline = BrepTessellator.TessellateAvailable(source, Options(recover: false, interiorBudget, refineInterior));
        var options = Options(recover: true, interiorBudget, refineInterior);
        var direct = BrepTessellator.TessellateAvailable(source, options);
        var plan = BrepTessellator.PrepareAvailable(source, options);
        var prepared = plan.Evaluate();

        var refusal = baseline.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(0);
        await Assert.That(refusal.Reason.Contains("sampled boundary chords still intersect", StringComparison.Ordinal)).IsTrue();
        await Assert.That(baseline.LenientFaces.Length).IsEqualTo(0);
        await Assert.That(baseline.Triangles.All(triangle => triangle.Face == 1)).IsTrue();
        await Assert.That(direct.UnmeshedFaces.Length).IsEqualTo(0);
        await Assert.That(direct.LenientFaces.Single()).IsEqualTo(new BrepLenientFace(0, refusal.Reason));
        await Assert.That(prepared.LenientFaces.SequenceEqual(direct.LenientFaces)).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(direct.UnsampledEdges.Length).IsEqualTo(0);
        await Assert.That(direct.Triangles.Count(triangle => triangle.Face == 1)).IsEqualTo(baseline.Triangles.Length);
        for (var edge = 0; edge < source.Edges.Length; edge++)
            await Assert.That(direct.EdgeVertices[edge].Select(index => direct.Vertices[index])
                .SequenceEqual(baseline.EdgeVertices[edge].Select(index => baseline.Vertices[index]))).IsTrue();

        var fixedIndices = direct.EdgeVertices.Take(FaceStationCount).SelectMany(indices => indices).ToHashSet();
        var initialIndices = direct.EdgeVertices.Take(FaceStationCount).Select(indices => indices[0]).ToHashSet();
        // Every initial edge of this fixture fits the chord tolerance with its two end samples.
        // The extra samples are the failed strict repair, still public but outside the recovered chart.
        await Assert.That(initialIndices.Count).IsEqualTo(FaceStationCount);
        await Assert.That(fixedIndices.Count > initialIndices.Count).IsTrue();
        var facets = direct.Triangles.Where(triangle => triangle.Face == 0).ToArray();
        await Assert.That(facets.Length > 0).IsTrue();
        foreach (var facet in facets)
        {
            var a = direct.Vertices[facet.A];
            var b = direct.Vertices[facet.B];
            var c = direct.Vertices[facet.C];
            await Assert.That(a != b && b != c && c != a).IsTrue();
        }
        var used = facets.SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C }).ToHashSet();
        await Assert.That(used.Any(initialIndices.Contains)).IsTrue();
        await Assert.That(used.Where(fixedIndices.Contains).All(initialIndices.Contains)).IsTrue();
        var inside = used.Where(index => !fixedIndices.Contains(index)).Select(index => direct.Vertices[index]).ToArray();
        var enabledBudget = refineInterior ? interiorBudget : 0;
        await Assert.That(inside.Length <= enabledBudget).IsTrue();
        await Assert.That(inside.Length == 0).IsEqualTo(enabledBudget == 0);
        foreach (var point in inside)
            await Assert.That(point.Z).IsEqualTo(Lift(new(point.X / 40, point.Y / 40)).Z).Within(2e-12);
    }

    /// <summary>Rejects distinct chart corners that coincide or lie on one line after lifting a folded spline.</summary>
    [Test]
    public async Task Should_keep_only_facets_with_spatial_area_after_a_folded_lift()
    {
        Point3d[] sites = [Fold(0, .25), Fold(0, .75), Fold(1, .25), Fold(.5, .25), Fold(.75, .5)];
        PlanarTriangulation.ChartTriangle repeated = new(0, 1, 4);
        PlanarTriangulation.ChartTriangle collinear = new(0, 3, 2);
        PlanarTriangulation.ChartTriangle valid = new(0, 2, 4);
        await Assert.That(BrepTessellator.RetainLenientSpatialFacets(sites, [repeated, collinear]).Length).IsEqualTo(0);
        var retained = BrepTessellator.RetainLenientSpatialFacets(sites, [repeated, collinear, valid]);
        await Assert.That(retained.Single()).IsEqualTo(valid);

        static Point3d Fold(double u, double v)
        {
            var d = (v - .5) * (v - .5);
            return new(u, d, u * d);
        }
    }

    /// <summary>Retains one lenient facet when six original chart sites represent three held positions.</summary>
    [Test]
    public async Task Should_fill_a_crossing_sliver_over_three_repeated_held_positions()
    {
        var (source, corners) = MakeRepeatedSliverRecord();
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var disabled = new BrepTessellationOptions(.01) { UseStructuredFaceGrids = true };
        var enabled = new BrepTessellationOptions(.01) { UseStructuredFaceGrids = true, RecoverCrossingFaces = true };
        var ordinary = BrepTessellator.TessellateAvailable(source, disabled);
        var recovered = BrepTessellator.TessellateAvailable(source, enabled);
        var prepared = BrepTessellator.PrepareAvailable(source, enabled).Evaluate();

        var refusal = ordinary.UnmeshedFaces.Single();
        await Assert.That(refusal.Face).IsEqualTo(0);
        await Assert.That(refusal.Reason.Contains("sampled boundary chords still intersect", StringComparison.Ordinal)).IsTrue();
        await Assert.That(recovered.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(recovered.LenientFaces.Single()).IsEqualTo(new BrepLenientFace(0, refusal.Reason));
        var facet = recovered.Triangles.Single(triangle => triangle.Face == 0);
        var held = new[] { recovered.Vertices[facet.A], recovered.Vertices[facet.B], recovered.Vertices[facet.C] }.ToHashSet();
        await Assert.That(held.SetEquals(corners)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(recovered.Triangles)).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(recovered.Vertices)).IsTrue();
        await Assert.That(prepared.LenientFaces.SequenceEqual(recovered.LenientFaces)).IsTrue();
        for (var edge = 0; edge < source.Edges.Length; edge++)
            await Assert.That(recovered.EdgeVertices[edge].Select(index => recovered.Vertices[index])
                .SequenceEqual(ordinary.EdgeVertices[edge].Select(index => ordinary.Vertices[index]))).IsTrue();
        await Assert.That(() => BrepTessellator.TessellateAll(source, enabled)).Throws<NotSupportedException>();
    }

    /// <summary>Keeps strictly valid fills and the analysis mesh's rejection of a genuine crossing.</summary>
    [Test]
    public async Task Should_keep_ordinary_mesh_contracts_when_recovery_is_requested()
    {
        var crossing = MakeRecord(Corners(crosses: true));
        var options = Options(recover: true, interiorBudget: 512);
        await Assert.That(() => BrepTessellator.TessellateAll(crossing, options)).Throws<NotSupportedException>();
        await Assert.That(() => BrepTessellator.CreateMesh(crossing, new BrepMeshSpecification(Chord), 40)).Throws<NotSupportedException>();

        var healthy = MakeRecord(Corners(crosses: false));
        var ordinary = BrepTessellator.TessellateAvailable(healthy, Options(recover: false, interiorBudget: 512));
        var unchanged = BrepTessellator.TessellateAvailable(healthy, options);
        await Assert.That(unchanged.UnmeshedFaces.Length).IsEqualTo(0);
        await Assert.That(unchanged.LenientFaces.Length).IsEqualTo(0);
        await Assert.That(unchanged.Vertices.SequenceEqual(ordinary.Vertices)).IsTrue();
        await Assert.That(unchanged.Triangles.SequenceEqual(ordinary.Triangles)).IsTrue();

        var malformed = healthy with { Faces = healthy.Faces.SetItem(0, healthy.Faces[0] with { Surface = null }) };
        var remaining = BrepTessellator.TessellateAvailable(malformed, options);
        await Assert.That(remaining.UnmeshedFaces.Single().Face).IsEqualTo(0);
        await Assert.That(remaining.LenientFaces.Length).IsEqualTo(0);
    }

    private static BrepTessellationOptions Options(bool recover, int interiorBudget, bool refineInterior = true) => new(Chord)
    {
        RecoverCrossingFaces = recover,
        RefineSurfaceInterior = refineInterior,
        UseFaceSizing = true,
        MaximumInteriorPointsPerFace = interiorBudget,
    };

    private static BrepRecord MakeRecord(Coordinate2[] corners)
    {
        var uv = new Coordinate2[FaceStationCount];
        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % corners.Length];
            for (var j = 0; j < StationsPerSide; j++)
            {
                var f = (double)j / StationsPerSide;
                uv[i * StationsPerSide + j] = new(a.X + (b.X - a.X) * f, a.Y + (b.Y - a.Y) * f);
            }
        }
        var points = uv.Select(Lift).ToArray();
        List<VertexRecord> vertices = [.. points.Select(point => new VertexRecord(point, null))];
        var edges = new List<EdgeRecord>();
        var firstTrims = new List<TrimRecord>();
        for (var i = 0; i < uv.Length; i++)
        {
            var next = (i + 1) % uv.Length;
            var spatial = LiftedSegment(uv[i], uv[next], points[i], points[next]);
            edges.Add(new(spatial, 0, 1, i, next, false, null));
            firstTrims.Add(new(i, null, false, new SplineCurve2dRecord(1, [uv[i], uv[next]], [0, 0, 1, 1])));
        }

        Coordinate2[] square = [new(0, 0), new(2, 0), new(2, 2), new(0, 2)];
        Coordinate3[] squarePoints = [.. square.Select(p => new Coordinate3(60 + p.X, p.Y, 0))];
        var start = vertices.Count;
        vertices.AddRange(squarePoints.Select(point => new VertexRecord(point, null)));
        var nextTrims = new List<TrimRecord>();
        for (var i = 0; i < square.Length; i++)
        {
            var next = (i + 1) % square.Length;
            nextTrims.Add(new(edges.Count, null, false, new SplineCurve2dRecord(1, [square[i], square[next]], [0, 0, 1, 1])));
            edges.Add(new(new SegmentRecord(squarePoints[i], squarePoints[next]), 0, 1, start + i, start + next, false, null));
        }

        // Managed tensor records are U-major. Native a_face_crossing_itself builds the same net V-major.
        var controls = new List<Coordinate3>();
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                controls.Add(new(20 * i, 20 * j, i == 1 && j == 1 ? 12 : 0));
        var surface = new SplineSurfaceRecord(2, 2, [.. controls], [.. SurfaceKnots], [.. SurfaceKnots], []);
        var plane = new PlaneSurfaceRecord(new(60, 0, 0), new(1, 0, 0), new(0, 1, 0));
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. firstTrims]), new([.. nextTrims])],
            [new(surface, [0], false, null), FaceRecord.FromPlane(plane, new(0, 0, 2, 2), [1])],
            [new([new(0, false)], []), new([new(1, false)], [])], [new(true, false, [new(0, false), new(1, false)])]);
    }

    // Direct Bézier product of the four affine factors in Z; this leaves true lifts between
    // the fixed native sample sites, without letting a spatial chord trigger unrelated refusal.
    private static SplineCurveRecord LiftedSegment(Coordinate2 a, Coordinate2 b, Coordinate3 start, Coordinate3 end)
    {
        var z = new double[5];
        double[] first = [a.X, 1 - a.X, a.Y, 1 - a.Y];
        double[] last = [b.X, 1 - b.X, b.Y, 1 - b.Y];
        for (uint mask = 0; mask < 16; mask++)
        {
            var degree = BitOperations.PopCount(mask);
            var product = 1d;
            for (var factor = 0; factor < 4; factor++)
                product *= (mask & (1u << factor)) == 0 ? first[factor] : last[factor];
            z[degree] += product;
        }
        var controls = new Coordinate3[5];
        controls[0] = start;
        controls[4] = end;
        for (var i = 1; i < 4; i++)
        {
            var t = i / 4d;
            controls[i] = new(start.X + (end.X - start.X) * t, start.Y + (end.Y - start.Y) * t, 48 * z[i] / DegreeFourBinomial[i]);
        }
        return new(4, [.. controls], [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], []);
    }

    private static Coordinate2[] Corners(bool crosses) =>
        [new(.1, .1), new(.9, .1), new(.9, .7), new(.7, .95), new(crosses ? .86 : .72, .8), new(.1, .9)];

    private static (BrepRecord Body, Coordinate3[] Corners) MakeRepeatedSliverRecord()
    {
        Coordinate2[] folded = [new(.25, .25), new(.25, .75), new(.5, .75), new(.5, .25),
            new(.75, .3125), new(.75, .6875)];
        var points = folded.Select(FoldedPoint).ToArray();
        // S(u,v) = (u, q(v), u*q(v)), where q(v) = (v - 0.5)^2. Each of the paired
        // stations has the exact same lift. The collapsed B carrier and the segment CA
        // have crossing pcurves, but B is farther than the contact-repair reach from CA.
        // The V chart continues to 2 so its natural endpoints do not close around the fold.
        var surface = new SplineSurfaceRecord(1, 2,
            [new(0, .25, 0), new(0, -.75, 0), new(0, 2.25, 0),
                new(1, .25, .25), new(1, -.75, -.75), new(1, 2.25, 2.25)],
            [0, 0, 1, 1], [0, 0, 0, 2, 2, 2], []);
        Coordinate2[] square = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        var plane = new PlaneSurfaceRecord(new(3, 0, 0), new(1, 0, 0), new(0, 1, 0));
        List<VertexRecord> vertices = [];
        List<EdgeRecord> edges = [];
        var sliver = AddLoop(folded, points);
        var control = AddLoop(square, square.Select(uv => new Coordinate3(3 + uv.X, uv.Y, 0)).ToArray());
        var body = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [sliver, control],
            [new(surface, [0], false, null), FaceRecord.FromPlane(plane, new(0, 0, 1, 1), [1])],
            [new([new(0, false)], []), new([new(1, false)], [])], [new(true, false, [new(0, false), new(1, false)])]);
        return (body, [points[0], points[2], points[4]]);

        LoopRecord AddLoop(Coordinate2[] uv, Coordinate3[] spatial)
        {
            var offset = vertices.Count;
            vertices.AddRange(spatial.Select(point => new VertexRecord(point, null)));
            List<TrimRecord> trims = [];
            for (var i = 0; i < uv.Length; i++)
            {
                var next = (i + 1) % uv.Length;
                trims.Add(new(edges.Count, null, false, new SplineCurve2dRecord(1, [uv[i], uv[next]], [0, 0, 1, 1])));
                edges.Add(new(new SegmentRecord(spatial[i], spatial[next]), 0, 1, offset + i, offset + next, false, null));
            }
            return new([.. trims]);
        }

        static Coordinate3 FoldedPoint(Coordinate2 uv)
        {
            var side = uv.Y - .5;
            var q = side * side;
            return new(uv.X, q, uv.X * q);
        }
    }

    private static Coordinate3 Lift(Coordinate2 uv) =>
        new(40 * uv.X, 40 * uv.Y, 48 * uv.X * (1 - uv.X) * uv.Y * (1 - uv.Y));
}
