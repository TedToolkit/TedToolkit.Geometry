using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CatmullClarkSubdivisionTests
{
    private static readonly Point3d[] Quad = [default, new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)];
    private static readonly ImmutableArray<int>[] QuadFaces = [[0, 1, 2, 3]];
    private static readonly double[] QuadCorners = [.5, 0, 0, 10];

    [Test]
    public async Task Should_refine_the_native_open_boundary_and_preserve_order_and_constraints()
    {
        var native = await ReadNative();
        await Assert.That(CatmullClarkSubdivision3d.TryRefine(Quad, QuadFaces, out var step, cornerSharpness: QuadCorners)).IsTrue();
        await SplineSpaceTests.Match(Points(step!.Controls.AsSpan()), native["quad-step"], "fractional boundary");
        ImmutableArray<int>[] expectedFaces = [[0, 4, 8, 7], [1, 5, 8, 4], [2, 6, 8, 5], [3, 7, 8, 6]];
        for (var i = 0; i < expectedFaces.Length; i++)
            await Assert.That(step.Faces[i].AsSpan().SequenceEqual(expectedFaces[i].AsSpan())).IsTrue();
        await Assert.That(step.CornerSharpness[0]).IsEqualTo(0);
        await Assert.That(step.CornerSharpness[3]).IsEqualTo(10);

        var transformed = Quad.Select(p => new Point3d(3 * p.X + 4, 3 * p.Y - 2, 7)).ToArray();
        await Assert.That(CatmullClarkSubdivision3d.TryRefine(transformed, QuadFaces, out var moved, cornerSharpness: QuadCorners)).IsTrue();
        for (var i = 0; i < step.Controls.Length; i++)
        {
            var original = step.Controls[i];
            await Assert.That(moved!.Controls[i]).IsEqualTo(new Point3d(3 * original.X + 4, 3 * original.Y - 2, 7));
        }

        await Assert.That(CatmullClarkSubdivision3d.TryRefine(Quad.AsSpan(0, 3), [[0, 1, 2]], out var triangle)).IsTrue();
        await SplineSpaceTests.Match(Points(triangle!.Controls.AsSpan()), native["triangle-step"], "polygon source");
        await Assert.That(triangle.Faces.Length).IsEqualTo(3);
        await Assert.That(triangle.Faces.All(face => face.Length == 4)).IsTrue();
    }

    [Test]
    public async Task Should_match_native_closed_and_semisharp_steps_and_refuse_forged_incidence()
    {
        var native = await ReadNative();
        var cube = Cube();
        await Assert.That(CatmullClarkSubdivision3d.TryRefine(cube, out var smooth)).IsTrue();
        await SplineSpaceTests.Match(Points(smooth!.Controls.AsSpan()), native["cube-step"], "smooth cube");
        for (var i = 0; i < cube.Controls.Length; i++)
            await Assert.That(smooth.Controls[i].OffsetFrom(cube.Controls[i].OffsetFrom(default).Scale(5d / 9).AsPoint()).Length).IsLessThan(1e-14);
        var faces = cube.Faces.ToArray().Select(face => ImmutableArray.Create(face.A, face.B, face.C, face.D)).ToArray();
        var points = cube.Controls.ToArray();
        var (edges, incidence) = BuildIncidence(faces, points.Length);
        for (var i = 0; i < incidence.Length; i++)
            incidence[i] = [.. incidence[i].Reverse()];
        edges[0] = edges[0] with { Sharpness = .25 };
        edges[3] = edges[3] with { Sharpness = .75 };
        var coordinates = FormCageConverter.ToRecord(cube).Controls;
        var corners = new double[8];
        await Assert.That(SubdivisionOperations.TryEvaluateStep(coordinates.AsSpan(), faces, edges, incidence, corners, out var semi)).IsTrue();
        await SplineSpaceTests.Match(semi.SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray(), native["cube-creases"], "semi-sharp cube");

        var reversedEdges = edges.Reverse().ToArray();
        var reordered = incidence.Select(row => row.Select(i => edges.Length - 1 - i).ToImmutableArray()).ToArray();
        await Assert.That(CatmullClarkSubdivision3d.TryEvaluateStep(points, faces, reversedEdges, reordered, corners, out var changed)).IsTrue();
        for (var i = 0; i < edges.Length; i++)
        {
            var original = semi[points.Length + edges.Length - 1 - i];
            await Assert.That(changed[points.Length + i]).IsEqualTo(new Point3d(original.X, original.Y, original.Z));
        }

        var repeated = incidence.ToArray();
        repeated[0] = repeated[0].SetItem(0, repeated[0][1]);
        var wrongOwners = edges.ToArray();
        wrongOwners[0] = edges[0] with { FirstFace = edges[0].SecondFace!.Value, SecondFace = edges[0].FirstFace };
        var winding = faces.ToArray();
        winding[0] = [.. winding[0].Reverse()];
        var duplicate = edges.ToArray();
        duplicate[1] = duplicate[0];
        await SplineSpaceTests.Match([
            Flag(!CatmullClarkSubdivision3d.TryEvaluateStep(points, faces, edges, repeated, corners, out _)),
            Flag(!CatmullClarkSubdivision3d.TryEvaluateStep(points, faces, wrongOwners, incidence, corners, out _)),
            Flag(!CatmullClarkSubdivision3d.TryEvaluateStep(points, winding, edges, incidence, corners, out _)),
            Flag(!CatmullClarkSubdivision3d.TryEvaluateStep(points, faces, duplicate, incidence, corners, out _)),
        ], native["incidence-refusals"], "forged incidence");
    }

    [Test]
    public async Task Should_reject_disconnected_vertex_fans_and_propagate_only_authored_creases()
    {
        Point3d[] points = [default, new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0), new(0, -1, 0)];
        await Assert.That(CatmullClarkSubdivision3d.TryRefine(points, [[0, 1, 2], [0, 3, 4]], out _)).IsFalse();
        var cube = Cube();
        SubdivisionCrease[] creases = [new(new(1, 0), 1.75), new(new(3, 0), 10)];
        await Assert.That(CatmullClarkSubdivision3d.TryRefine(cube, out var result, creases)).IsTrue();
        SubdivisionCrease[] expected =
        [
            new(new(0, 8), .75), new(new(1, 8), .75), new(new(0, 11), 10), new(new(3, 11), 10),
        ];
        await Assert.That(result!.Creases.AsSpan().SequenceEqual(expected)).IsTrue();
        await Assert.That(CatmullClarkSubdivision3d.TryRefine(result.Controls.AsSpan(), result.Faces.AsSpan(), out var again,
            result.Creases.AsSpan(), result.CornerSharpness.AsSpan())).IsTrue();
        await Assert.That(again!.Creases.Length).IsEqualTo(4);
        await Assert.That(again.Creases.All(edge => edge.Sharpness == 10)).IsTrue();
    }

    [Test]
    public async Task Should_evaluate_native_limits_for_open_sharp_and_smooth_quad_fans()
    {
        var native = await ReadNative();
        var cage = new FormControlCage3d(Quad, [new(0, 1, 2, 3)]);
        await Assert.That(SubdivisionOperations.TryEvaluateLimitVertices(FormCageConverter.ToRecord(cage), out var limits,
            cornerSharpness: QuadCorners)).IsTrue();
        var values = limits.SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray();
        // The semi-sharp corner is iterated to the native relative convergence tolerance.
        for (var i = 0; i < values.Length; i++)
            await Assert.That(Math.Abs(values[i] - native["quad-limits"][i])).IsLessThan(1e-11);
        var cube = Cube();
        await Assert.That(CatmullClarkSubdivision3d.TryEvaluateLimitVertices(cube, out var smooth)).IsTrue();
        await SplineSpaceTests.Match(Components(smooth[0]), native["vertex-masks"][..3], "smooth limit stencil");
        for (var i = 0; i < smooth.Length; i++)
            await Assert.That(smooth[i].OffsetFrom(cube.Controls[i].OffsetFrom(default).Scale(.5).AsPoint()).Length).IsLessThan(1e-14);
        await SplineSpaceTests.Match([
            .. Components(CatmullClarkSubdivision3d.GetCreaseLimit(Quad[0], Quad[1], Quad[3])),
            CatmullClarkSubdivision3d.DecaySharpness(.5), CatmullClarkSubdivision3d.DecaySharpness(1.75),
            CatmullClarkSubdivision3d.DecaySharpness(10),
        ], native["vertex-masks"][3..], "crease stencil and sharpness decay");
        await Assert.That(CatmullClarkSubdivision3d.TryEvaluateLimitVertices(cube, out var dart, [new(new(0, 1), .25)])).IsTrue();
        await Assert.That(dart[0].OffsetFrom(smooth[0]).Length).IsGreaterThan(1e-3);
    }

    [Test]
    public async Task Should_convert_native_bicubic_weights_to_a_v_fast_evaluable_surface()
    {
        var native = await ReadNative();
        var net = new Point3d[16];
        for (var u = 0; u < 4; u++)
        for (var v = 0; v < 4; v++)
            net[4 * u + v] = new(u, 2 * v, u * u - v * v + u * v);
        await Assert.That(CatmullClarkSubdivision3d.TryCreateRegularBezierPatch(net, out var patch)).IsTrue();
        var nativeOrder = new List<double>();
        for (var v = 0; v < 4; v++)
        for (var u = 0; u < 4; u++)
            nativeOrder.AddRange(Components(patch!.ControlPoints[4 * u + v]));
        await SplineSpaceTests.Match(nativeOrder.ToArray(), native["bezier-patch"], "uniform Bézier mask");
        var point = patch!.Evaluate(.23, .74);
        await Assert.That(Math.Abs(point.X - 1.23) + Math.Abs(point.Y - 3.48)).IsLessThan(1e-13);
    }

    [Test]
    public async Task Should_preserve_native_mesh_normals_and_trim_wall_station_order()
    {
        var native = await ReadNative();
        Point3d[] points = [default, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        await Assert.That(SubdivisionMeshNormals.TryCompute(points, [(0, 1, 2), (0, 2, 3)], out var normals)).IsTrue();
        await SplineSpaceTests.Match(normals.SelectMany(Components).ToArray(), native["normals"], "area normals");
        await Assert.That(SubdivisionMeshNormals.TryCompute(points, [(0, 0, 0)], out var fallback)).IsTrue();
        await Assert.That(fallback.All(n => n == new Vector3d(0, 0, 1))).IsTrue();
        await Assert.That(SubdivisionMeshNormals.TryCompute([default, new(0, 1e-6, 0), new(0, 0, 1e-6)], [(0, 1, 2)],
            out var tiny)).IsTrue();
        await SplineSpaceTests.Match(tiny.SelectMany(Components).ToArray(), native["tiny-normals"], "normal length floor");
        await Assert.That(SubdivisionMeshNormals.TryCompute(points, [(0, 1, int.MaxValue)], out _)).IsFalse();

        var end = new Point3d(1, 1, 0);
        LineSegment3d seam = new(default, end);
        var lift = new Vector3d(0, 0, 2);
        await Assert.That(CatmullClarkSubdivision3d.TryCreateTrimWall([default, points[1], end], seam, lift, out var wall)).IsTrue();
        await SplineSpaceTests.Match([
            .. Points(wall!.Top.AsSpan()), .. wall.ReversedNormals.SelectMany(Components),
            .. Components(wall.StartControl), .. Components(wall.EndControl),
        ], native["trim-wall"], "directed ruled wall");
        await Assert.That(wall.ReversedNormals[0]).IsEqualTo(new Vector3d(-1, 0, 0));
        await Assert.That(wall.ReversedNormals[^1]).IsEqualTo(new Vector3d(0, 1, 0));
        await SplineSpaceTests.Match([
            Flag(!CatmullClarkSubdivision3d.TryCreateTrimWall([default, points[1]], new(default, points[1]), new(1, 0, 0), out _)),
            Flag(!CatmullClarkSubdivision3d.TryCreateTrimWall([default, new(100_000, 0, 0)], seam, new(1, 0, 0), out _)),
            Flag(!CatmullClarkSubdivision3d.TryMoveTrimWall(new(0, 0, 1), new(0, 0, -1), out _)),
            Flag(!CatmullClarkSubdivision3d.TryCreateTrimWall([default, new(1e-10, 0, 0)], seam, new(0, 0, 1), out _)),
        ], native["wall-refusals"], "wall refusals");
    }

    [Test]
    public async Task Should_match_native_ordered_centroid_edit_displacement_and_mirror_projection()
    {
        var native = await ReadNative();
        var x = new Point3d(1, 0, 0);
        await Assert.That(CatmullClarkSubdivision3d.TryGetCentroid([new(1e16, 0, 0), x, new(-1e16, 0, 0)], out var center)).IsTrue();
        await Assert.That(CatmullClarkSubdivision3d.TryGetMirrorTangent(new(6, 2, -5), 0, out var tangent)).IsTrue();
        await SplineSpaceTests.Match([
            .. Components(center), .. Components(tangent),
            Flag(CatmullClarkSubdivision3d.HasLimitConverged(x, new(1, 1e-13, 0))),
            Flag(CatmullClarkSubdivision3d.HasLimitConverged(x, new(1, 1e-11, 0))),
            Flag(CatmullClarkSubdivision3d.IsExtrusionDisplacement(new(0, 0, 1))),
            Flag(CatmullClarkSubdivision3d.IsExtrusionDisplacement(default)),
            Flag(!CatmullClarkSubdivision3d.TryGetMirrorTangent(new(1, 0, 0), 0, out _)),
        ], native["auxiliary"], "ordered masks");
    }

    private static FormControlCage3d Cube()
    {
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Box, new(new(2, 2, 2), (1, 1, 1)), out var result);
        return result!;
    }

    private static (SubdivisionEdge[] Edges, ImmutableArray<int>[] Incidence) BuildIncidence(ImmutableArray<int>[] faces, int count)
    {
        var map = new Dictionary<(int, int), int>();
        var edges = new List<SubdivisionEdge>();
        for (var f = 0; f < faces.Length; f++)
        {
            var face = faces[f];
            for (var j = 0; j < face.Length; j++)
            {
                var (a, b) = (face[j], face[(j + 1) % face.Length]);
                var key = (Math.Min(a, b), Math.Max(a, b));
                if (map.TryGetValue(key, out var i))
                    edges[i] = edges[i] with { SecondFace = f };
                else
                {
                    map.Add(key, edges.Count);
                    edges.Add(new(new(key.Item1, key.Item2), f, null));
                }
            }
        }
        var rows = new ImmutableArray<int>[count];
        for (var i = 0; i < count; i++)
        {
            var control = i;
            rows[i] = [.. Enumerable.Range(0, edges.Count).Where(edge =>
                edges[edge].Vertices.Start == control || edges[edge].Vertices.End == control)];
        }
        return (edges.ToArray(), rows);
    }

    private static double[] Points(ReadOnlySpan<Point3d> points) => points.ToArray().SelectMany(Components).ToArray();
    private static double[] Components(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Components(Vector3d vector) => [vector.X, vector.Y, vector.Z];
    private static double Flag(bool value) => value ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("catmull_clark", "TEDTOOLKIT_CATMULL_CLARK_REFERENCE");
}
