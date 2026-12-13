using System.Collections.Immutable;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceTessellationPlanTests
{
    /// <summary>Evaluates authored charts from the original native placement fixture.</summary>
    [Test]
    public async Task Should_evaluate_rational_and_revolved_faces_with_shared_fixed_edge_points()
    {
        var reference = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var w = Math.Sqrt(.5);
        var spline = new BSplineSurface(2, 1, [new(1, 0, 0), new(1, 0, 2), new(1, 1, 0), new(1, 1, 2), new(0, 1, 0), new(0, 1, 2)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
        var profile = new BSplineCurve(1, [new(2, 0, 0), new(3, 0, 1)], [0, 0, 1, 1]);
        var revolve = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1),
            new(new(1, 2, 3), new(1, 0, 0), new(0, 0, 1), new(0, -1, 0)), profileParameterFirst: true);
        SurfaceTessellationNode[] nodes = [new(new(.1, .2), new(1, 2, 3)), new(new(.7, .4)), new(new(.3, .9))];
        var plan = new SurfaceTessellationPlan([new(0, spline, [.. nodes], [(0, 1, 2)]), new(1, revolve, [.. nodes], [(0, 1, 2)])],
            [new([new(1, 2, 3), new(1, 1, 1)], [0, 1])]);
        var placement = Transform3d.Identity.Rotate(new(0, 0, 1), .6).Translate(new(5, -2, 7));
        foreach (var (key, candidate) in new[] { ("original", plan), ("moved", plan.TransformRigid(placement)) })
        {
            var expected = reference["mesh-placement-" + key];
            var mesh = candidate.EvaluateParallel(2);
            await Assert.That(mesh.UnmeshedFaces.Length).IsEqualTo(0);
            await Assert.That(mesh.Vertices.Length).IsEqualTo(7);
            await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
            for (var i = 0; i < 6; i++)
            {
                var point = mesh.Vertices[i];
                await Check(new(point.X, point.Y, point.Z), expected, i * 3);
            }
            var normals = mesh.CornerNormals.SelectMany(corner => new[] { corner.A, corner.B, corner.C }).ToArray();
            for (var i = 0; i < normals.Length; i++)
                await Check(normals[i]!.Value, expected, (i + 6) * 3);
            for (var i = 0; i < 2; i++)
            {
                var point = mesh.Vertices[mesh.EdgeVertices[0][i]];
                await Check(new(point.X, point.Y, point.Z), expected, (i + 12) * 3);
            }
            await Assert.That(mesh.Vertices[0]).IsEqualTo(mesh.Vertices[3]);
            await Assert.That(mesh.EdgeFaces[0].SequenceEqual([0, 1])).IsTrue();
        }
        await Assert.That(plan.VertexCount).IsEqualTo(6);
        await Assert.That(plan.GetFacesWithTriangles(3).SequenceEqual([true, true, false])).IsTrue();
        await Assert.That(() => plan.TransformRigid(Transform3d.Identity.Scale(new(-1, 1, 1)))).Throws<ArgumentException>();
        await Assert.That(() => plan.Evaluate(new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Keeps output order, shared edges, and per-face failures across concurrent and serial evaluations.</summary>
    [Test]
    public async Task Should_assemble_ordered_faces_and_keep_independent_refusals()
    {
        var valid = CreateFace("pole-limit") with { Face = 7 };
        var refused = CreateFace("zero-weight") with { Face = 2 };
        var next = CreateFace("reflected-revolution") with { Face = 1 };
        var plan = new SurfaceTessellationPlan([valid, refused, next], [new([default, new(9, 8, 7)], [7, 2])]);
        var serial = plan.Evaluate();
        var parallel = plan.EvaluateParallel(3);

        await Assert.That(parallel.Triangles.Select(triangle => triangle.Face).SequenceEqual([7, 7, 1])).IsTrue();
        await Assert.That(parallel.UnmeshedFaces.Single().Face).IsEqualTo(2);
        await Assert.That(parallel.Vertices.SequenceEqual(serial.Vertices)).IsTrue();
        await Assert.That(parallel.Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        await Assert.That(parallel.CornerNormals.SequenceEqual(serial.CornerNormals)).IsTrue();
        await Assert.That(parallel.UnmeshedFaces.SequenceEqual(serial.UnmeshedFaces)).IsTrue();
        await Assert.That(parallel.EdgeVertices[0].SequenceEqual(serial.EdgeVertices[0])).IsTrue();
        await Assert.That(parallel.EdgeVertices[0][0]).IsEqualTo(0);
        await Assert.That(plan.EvaluateParallel(1).Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        await Assert.That(() => plan.EvaluateParallel(0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => plan.EvaluateParallel(3, new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Welds signed-zero fixed samples while retaining separate evaluated nodes at identical positions.</summary>
    [Test]
    public async Task Should_weld_only_fixed_nodes_and_edge_samples()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var negativeZero = BitConverter.Int64BitsToDouble(long.MinValue);
        SurfaceTessellationNode[] nodes = [new(default, new(negativeZero, 0, 0)), new(new(1, 0)), new(new(0, 1))];
        var first = new SurfaceTessellationFace(7, plane, [.. nodes], [(0, 1, 2), (0, 1, 3)]);
        nodes[0] = new(default, new Point3d());
        var second = new SurfaceTessellationFace(2, plane, [.. nodes], [(0, 1, 2)]);
        var plan = new SurfaceTessellationPlan([first, second],
            [new([default, new(1, 0, 0)], [7, 2]), new([new(1, 0, 0), new(9, 8, 7)], [])]);

        var mesh = plan.EvaluateWelded();
        await Assert.That(mesh.UnmeshedFaces).IsEmpty();
        await Assert.That(mesh.CornerNormals).IsEmpty();
        await Assert.That(mesh.Vertices.Length).IsEqualTo(7);
        await Assert.That(BitConverter.DoubleToInt64Bits(mesh.Vertices[0].X)).IsEqualTo(long.MinValue);
        await Assert.That(mesh.Vertices[1]).IsEqualTo(mesh.Vertices[3]);
        await Assert.That(mesh.Vertices[1]).IsEqualTo(mesh.Vertices[5]);
        await Assert.That(mesh.Vertices[2]).IsEqualTo(mesh.Vertices[4]);
        await Assert.That(mesh.Vertices[6].X).IsEqualTo(9d);
        await Assert.That(mesh.Triangles.SequenceEqual([new(0, 1, 2, 7), new(0, 3, 4, 2)])).IsTrue();
        await Assert.That(mesh.EdgeVertices[0].SequenceEqual([0, 5])).IsTrue();
        await Assert.That(mesh.EdgeVertices[1].SequenceEqual([5, 6])).IsTrue();
        await Assert.That(mesh.EdgeFaces[0].SequenceEqual([7, 2])).IsTrue();
        await Assert.That(mesh.GetFacesWithTriangles(8).SequenceEqual([false, false, true, false, false, false, false, true])).IsTrue();
        await Assert.That(plan.Evaluate().Triangles[1].A).IsEqualTo(3);

        var moved = plan.TransformRigid(Transform3d.Identity.Translate(new(5, -2, 7))).EvaluateWelded();
        await Assert.That(moved.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();
        await Assert.That(moved.EdgeVertices[0].SequenceEqual(mesh.EdgeVertices[0])).IsTrue();
        await Assert.That(moved.Vertices[0].X).IsEqualTo(5d);
    }

    /// <summary>Welds by rounded placed coordinates and retains in-range triangles with repeated indices.</summary>
    [Test]
    public async Task Should_weld_newly_coincident_placed_points_and_keep_raw_triangle_indices()
    {
        const double shift = 1L << 53;
        Point3d first = default;
        Point3d second = new(1, 0, 0);
        Point3d third = new(0, 1, 0);
        var face = new SurfaceTessellationFace(0, null, [new(default, first), new(default, second), new(default, third)],
            [(0, 1, 2), (2, 2, 1)]);
        var plan = new SurfaceTessellationPlan([face], [new([second, first], [0])]);
        var original = plan.EvaluateWelded();
        await Assert.That(original.Vertices.Length).IsEqualTo(3);
        await Assert.That(original.Triangles.SequenceEqual([new(0, 1, 2, 0), new(2, 2, 1, 0)])).IsTrue();
        await Assert.That(original.EdgeVertices[0].SequenceEqual([1, 0])).IsTrue();

        // At 2^53 the binary64 spacing above the translation is two and the halfway point rounds down.
        var placed = plan.TransformRigid(Transform3d.Identity.Translate(new(shift, 0, 0))).EvaluateWelded();
        await Assert.That(placed.Vertices.Length).IsEqualTo(2);
        await Assert.That(placed.Vertices[0].X).IsEqualTo(shift);
        await Assert.That(placed.Triangles.SequenceEqual([new(0, 0, 1, 0), new(1, 1, 0, 0)])).IsTrue();
        await Assert.That(placed.EdgeVertices[0].SequenceEqual([0, 0])).IsTrue();
    }

    /// <summary>Keeps the pinned welded buffer ordering and face refusal during serial and parallel evaluation.</summary>
    [Test]
    public async Task Should_weld_an_ordered_grid_with_the_same_indices_in_parallel()
    {
        // solidcore-tess/src/spec.rs::welded_tests::parallel_welded_matches_serial_bit_for_bit.
        var w = Math.Sqrt(.5);
        var cylinder = new BSplineSurface(2, 1,
            [new(1, 0, 0), new(1, 0, 2), new(1, 1, 0), new(1, 1, 2), new(0, 1, 0), new(0, 1, 2)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
        var collapsed = new BSplineSurface(1, 1, new Point3d[4], [0, 0, 1, 1], [0, 0, 1, 1]);
        Point3d sharedA = new(1, 0, 0);
        Point3d sharedB = new(0, 1, 0);
        var nodes = Enumerable.Range(0, 64).Select(i => new SurfaceTessellationNode(new(i % 8 / 7d, i / 8 / 7d))).ToArray();
        nodes[0] = nodes[0] with { FixedPosition = sharedA };
        nodes[1] = nodes[1] with { FixedPosition = sharedB };
        var indices = ImmutableArray.CreateBuilder<(int A, int B, int C)>(98);
        for (var row = 0; row < 7; row++)
        for (var column = 0; column < 7; column++)
        {
            var i = row * 8 + column;
            indices.Add((i, i + 1, i + 8));
            indices.Add((i + 1, i + 9, i + 8));
        }
        var grid = indices.MoveToImmutable();
        var faces = Enumerable.Range(0, 8)
            .Select(i => new SurfaceTessellationFace(i, i == 4 ? collapsed : cylinder, [.. nodes], grid)).ToImmutableArray();
        var plan = new SurfaceTessellationPlan(faces, [new([sharedA, sharedB], [0, 1])]);
        var serial = plan.EvaluateWelded();
        var parallel = plan.EvaluateWeldedParallel(4);

        await Assert.That(serial.UnmeshedFaces.Single().Face).IsEqualTo(4);
        await Assert.That(serial.Vertices.Length).IsEqualTo(436);
        await Assert.That(serial.Triangles.Length).IsEqualTo(686);
        await Assert.That(serial.Triangles[0]).IsEqualTo(new MeshTriangle(0, 1, 8, 0));
        await Assert.That(serial.Triangles[98]).IsEqualTo(new MeshTriangle(0, 1, 70, 1));
        await Assert.That(serial.EdgeVertices[0].SequenceEqual([0, 1])).IsTrue();
        await Assert.That(parallel.Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        await Assert.That(parallel.UnmeshedFaces.SequenceEqual(serial.UnmeshedFaces)).IsTrue();
        await Assert.That(parallel.EdgeVertices[0].SequenceEqual(serial.EdgeVertices[0])).IsTrue();
        await Assert.That(parallel.Vertices.Select(point => Bits(point.X, point.Y, point.Z))
            .SequenceEqual(serial.Vertices.Select(point => Bits(point.X, point.Y, point.Z)))).IsTrue();
        await Assert.That(() => plan.EvaluateWeldedParallel(0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => plan.EvaluateWeldedParallel(4, new CancellationToken(true))).Throws<OperationCanceledException>();

        static (long X, long Y, long Z) Bits(double x, double y, double z) =>
            (BitConverter.DoubleToInt64Bits(x), BitConverter.DoubleToInt64Bits(y), BitConverter.DoubleToInt64Bits(z));
    }

    /// <summary>Reports failures in authored face order and retains welded geometry when only a pole normal fails.</summary>
    [Test]
    public async Task Should_weld_through_a_pole_rule_refusal_but_keep_regular_node_failures()
    {
        var pole = CreateFace("pole-average") with { Face = 2, Triangles = [(1, 2, 3)] };
        var invalid = CreateFace("zero-weight");
        var plan = new SurfaceTessellationPlan([invalid with { Face = 7 }, pole, invalid with { Face = 1 }],
            [new([new(9, 8, 7)], [7])]);

        var shaded = plan.Evaluate();
        await Assert.That(shaded.UnmeshedFaces.Select(face => face.Face).SequenceEqual([7, 2, 1])).IsTrue();
        await Assert.That(plan.EvaluateParallel(3).UnmeshedFaces.SequenceEqual(shaded.UnmeshedFaces)).IsTrue();
        var mesh = plan.EvaluateWelded();
        await Assert.That(mesh.UnmeshedFaces.Select(face => face.Face).SequenceEqual([7, 1])).IsTrue();
        await Assert.That(mesh.Triangles.Single()).IsEqualTo(new MeshTriangle(1, 2, 3, 2));
        await Assert.That(mesh.Vertices.Length).IsEqualTo(6);
        await Assert.That(mesh.EdgeVertices[0].Single()).IsEqualTo(5);
        await Assert.That(mesh.Vertices[5].X).IsEqualTo(9d);
        await Assert.That(mesh.CornerNormals).IsEmpty();
    }

    /// <summary>Requires incident oriented area at every declared averaged pole, including unused node indices.</summary>
    [Test]
    public async Task Should_validate_an_unused_averaged_pole_by_its_spatial_position()
    {
        var source = CreateFace("pole-average");
        var isolated = source with { Triangles = [(1, 2, 3)] };
        var coincident = source with
        {
            Face = 1,
            Nodes = source.Nodes.Add(new(new(.5, 1), new Point3d())),
            Triangles = [(5, 2, 1)],
        };
        var ordinary = isolated with { Face = 2, Nodes = isolated.Nodes.SetItem(0, new(new(.5, .5))) };
        var plan = new SurfaceTessellationPlan([isolated, coincident, ordinary]);

        await Assert.That(plan.GetFacesWithTriangles(3).SequenceEqual([true, true, true])).IsTrue();
        var serial = plan.Evaluate();
        await Assert.That(serial.UnmeshedFaces.Single().Face).IsEqualTo(0);
        await Assert.That(serial.UnmeshedFaces.Single().Reason).Contains("no oriented facet area");
        await Assert.That(serial.Triangles.Select(triangle => triangle.Face).SequenceEqual([1, 2])).IsTrue();
        await Assert.That(serial.Vertices.Length).IsEqualTo(11);
        await Assert.That(serial.Vertices[0]).IsEqualTo(serial.Vertices[5]);

        var parallel = plan.EvaluateParallel(3);
        await Assert.That(parallel.UnmeshedFaces.SequenceEqual(serial.UnmeshedFaces)).IsTrue();
        await Assert.That(parallel.Vertices.SequenceEqual(serial.Vertices)).IsTrue();
        await Assert.That(parallel.Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        await Assert.That(parallel.CornerNormals.SequenceEqual(serial.CornerNormals)).IsTrue();
    }

    /// <summary>Compares evaluated positions and corner normals on extrapolated surfaces and collapsed edges.</summary>
    [Test]
    [Arguments("pole-limit")]
    [Arguments("pole-average")]
    [Arguments("open-spline")]
    [Arguments("zero-weight")]
    [Arguments("reflected-revolution")]
    public async Task Should_match_authored_surface_evaluation_at_poles_and_open_ends(string key)
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        var expected = reference["authored-" + key];
        var plan = new SurfaceTessellationPlan([CreateFace(key)]);
        var mesh = plan.Evaluate();
        await Assert.That(mesh.UnmeshedFaces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(mesh.Triangles.Length).IsEqualTo((expected.Length - 1) / 18);
        await Assert.That(plan.GetFacesWithTriangles(1).Single()).IsTrue();
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var normals = mesh.CornerNormals[i];
            int[] indices = [triangle.A, triangle.B, triangle.C];
            Vector3d?[] corner = [normals.A, normals.B, normals.C];
            for (var j = 0; j < 3; j++)
            {
                var point = mesh.Vertices[indices[j]];
                await Check(new(point.X, point.Y, point.Z), expected, 1 + i * 18 + j * 6);
                await Check(corner[j]!.Value, expected, 4 + i * 18 + j * 6);
            }
        }
        if (key.StartsWith("pole-", StringComparison.Ordinal))
        {
            await Assert.That(mesh.Triangles[0].A).IsEqualTo(mesh.Triangles[1].A);
            await Assert.That(mesh.CornerNormals[0].A == mesh.CornerNormals[1].A).IsEqualTo(key == "pole-average");
        }
    }

    /// <summary>Matches source-index coverage and retains supplied positions and normals.</summary>
    [Test]
    public async Task Should_omit_invalid_indices_and_retain_authored_face_normals()
    {
        var reference = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var plan = new SurfaceTessellationPlan([Face(0, [(0, 1, 9)]), Face(1, []), Face(2, [(2, 1, 0)]),
            Face(3, [(0, 1, 2), (0, 1, 7)]), Face(7, [(0, 1, 2)])]);
        await Assert.That(plan.GetFacesWithTriangles(5).SequenceEqual(reference["mesh-placement-coverage"].Select(value => value != 0))).IsTrue();
        var mesh = plan.Evaluate();
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).SequenceEqual([2, 3, 7])).IsTrue();
        await Assert.That(mesh.CornerNormals[0].C).IsEqualTo(new Vector3d(0, -1, 0));
        await Assert.That(mesh.CornerNormals[0].A).IsEqualTo(new Vector3d(0, 0, -1));

        static SurfaceTessellationFace Face(int index, System.Collections.Immutable.ImmutableArray<(int, int, int)> facets) => new(index, null,
            [new(default, new Point3d(), new Vector3d(0, 1, 0)), new(default, new(1, 0, 0)), new(default, new(0, 1, 0))],
            facets, ReverseNormals: true);
    }

    private static SurfaceTessellationFace CreateFace(string key)
    {
        if (key.StartsWith("pole-", StringComparison.Ordinal))
        {
            var pole = new BSplineSurface(2, 1, [default, new(0, 0, 1), default, new(.5, 0, 1), default, new(1, 1, 1)],
                [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
            var rule = key == "pole-limit" ? TessellationPoleRule.LimitAlongU : TessellationPoleRule.Averaged;
            return new(0, pole, [new(default, new Point3d(), PoleRule: rule), new(new(0, 1)), new(new(.3, 1)),
                new(new(.7, 1)), new(new(1, 1))], [(0, 2, 1), (0, 4, 3)]);
        }
        if (key == "reflected-revolution")
        {
            var profile = new BSplineCurve(1, [new(2, 0, 0), new(3, 0, 1)], [0, 0, 1, 1]);
            var reflected = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1),
                new(new(1, 2, 3), new(-1, 0, 0), new(0, 1, 0), new(0, 0, 1)));
            return new(0, reflected, [new(new(.2, -.25)), new(new(.5, .4)), new(new(.8, 1.25))], [(0, 2, 1)], ReverseNormals: true);
        }
        var spline = new BSplineSurface(1, 1, [default, new(0, 1, .25), new(1, 0, 0), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 2, 2]);
        return new(0, spline, [new(new(key == "zero-weight" ? -1 : -.125, .2)), new(new(.5, .3)), new(new(.2, .8))], [(0, 1, 2)]);
    }

    private static async Task Check(Vector3d actual, double[] expected, int offset) =>
        await Assert.That(actual.Subtract(new(expected[offset], expected[offset + 1], expected[offset + 2])).Length).IsLessThan(2e-12);
}
