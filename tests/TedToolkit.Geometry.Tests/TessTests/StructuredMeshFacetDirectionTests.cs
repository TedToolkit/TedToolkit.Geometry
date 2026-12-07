using TedToolkit.Geometry.Tess;
using Side = TedToolkit.Geometry.Tess.PlanarTriangulation.Side;
using Triangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class StructuredMeshFacetDirectionTests
{
    /// <summary>Checks the saved native saddle flip at model scale and its analytical variants on either side of the facet direction cutoff.</summary>
    [Test]
    [Arguments(1d, true)]
    [Arguments(1e-4, true)]
    [Arguments(1e-5, false)]
    public async Task Should_flip_the_archived_saddle_only_when_its_facets_have_a_native_direction(double scale, bool flips)
    {
        var values = (await SolidCoreReference.ReadObservations("structured_mesh_sag", "TEDTOOLKIT_STRUCTURED_MESH_SAG_REFERENCE"))["flip-left"];
        var index = 0;
        var tolerance = Next() * scale;
        var budget = ReadInt();
        var allowFlip = ReadInt() == 1;
        var boundary = new Point2d[ReadInt()];
        var archived = new Point3d[boundary.Length];
        for (var i = 0; i < boundary.Length; i++)
        {
            boundary[i] = new(Next() * scale, Next() * scale);
            archived[i] = new(Next() * scale, Next() * scale, Next() * scale);
            index += 2;
        }
        var initial = ReadTriangles();
        var originalSag = Next();
        var flippedSag = Next();
        index += 3;
        await Assert.That(ReadInt()).IsEqualTo(0);
        var flipped = ReadTriangles();
        await Assert.That(index).IsEqualTo(values.Length);

        // Source capture: (u,v,1.1*u*v+.25*u²). Scaling both UV axes and model coordinates
        // together keeps its first partials and their cross independent of the facet sizes.
        var controls = new Point3d[9];
        for (var u = 0; u <= 2; u++)
            for (var v = 0; v <= 2; v++)
                controls[u * 3 + v] = new(.5 * u * scale, .5 * v * scale,
                    (1.1 * u * v * .25 + (u == 2 ? .25 : 0)) * scale);
        double[] knots = [0, 0, 0, scale, scale, scale];
        var surface = new BSplineSurface(2, 2, controls, knots, knots);
        var held = boundary.Select(uv => surface.Evaluate(uv.X, uv.Y)).ToArray();
        for (var i = 0; i < held.Length; i++)
            await Assert.That(held[i].OffsetFrom(archived[i]).Length / scale).IsLessThan(2e-13);
        foreach (var triangle in initial)
        {
            await Assert.That((FacetCrossLength(held, triangle) > 1e-9)).IsEqualTo(flips);
            var centroid = new Point2d((boundary[triangle.A].X + boundary[triangle.B].X + boundary[triangle.C].X) / 3,
                (boundary[triangle.A].Y + boundary[triangle.B].Y + boundary[triangle.C].Y) / 3);
            await Assert.That(Sample(centroid).Normal.HasValue).IsTrue();
        }

        var sag = new StructuredMeshSag(uv => Sample(uv), static (_, _) => false);
        var result = sag.Apply(boundary, held, new([], initial), tolerance, budget, allowFlip)!;
        await Assert.That(result.Grid.Triangles.SequenceEqual(flips ? flipped : initial)).IsTrue();
        var measured = sag.Measure(boundary, held, result.Grid);
        await Assert.That(measured.Maximum / scale).IsEqualTo(flips ? flippedSag : originalSag).Within(2e-13);
        await Assert.That(measured.Unmeasured).IsEqualTo(0);
        await CheckConnectivity(result, flips);

        StructuredMeshSag.Sample Sample(Point2d uv)
        {
            var (p, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            return ReadSample(p, du, dv);
        }

        Triangle[] ReadTriangles()
        {
            var triangles = new Triangle[ReadInt()];
            for (var i = 0; i < triangles.Length; i++)
                triangles[i] = new(ReadInt(), ReadInt(), ReadInt());
            return triangles;
        }

        double Next() => values[index++];
        int ReadInt() => (int)Next();
    }

    /// <summary>Checks that a facet cross length exactly at 1e-9 is rejected but its next representable value admits the flip.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_require_a_facet_cross_length_strictly_above_the_native_cutoff(bool above)
    {
        var crossLength = above ? Math.BitIncrement(1e-9) : 1e-9;
        const double width = 1d / 32768;
        const double heightScale = 4e-4;
        var height = crossLength * 32768;
        Point2d[] boundary = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        Triangle[] initial = [new(0, 1, 2), new(0, 2, 3)];
        var held = boundary.Select(uv => Sample(uv).Position).ToArray();
        foreach (var triangle in initial)
            await Assert.That(FacetCrossLength(held, triangle)).IsEqualTo(crossLength);

        var sag = new StructuredMeshSag(uv => Sample(uv), static (_, _) => false);
        var result = sag.Apply(boundary, held, new([], initial), 1e-5, 8)!;
        await CheckConnectivity(result, above);

        StructuredMeshSag.Sample Sample(Point2d q)
        {
            // A patch with zero height on all four sides, but steeper normals at the centroids
            // beside 0–2 (u+v=1) than at the centroids beside 1–3.
            var (u, v) = (q.X, q.Y);
            var a = u * (1 - u);
            var b = v * (1 - v);
            var side = u + v - 1;
            return ReadSample(new(width * u, height * v, heightScale * a * b * side),
                new(width, 0, heightScale * ((1 - 2 * u) * b * side + a * b)),
                new(0, height, heightScale * (a * (1 - 2 * v) * side + a * b)));
        }
    }

    private static StructuredMeshSag.Sample ReadSample(Point3d point, Vector3d du, Vector3d dv)
    {
        var cross = du.Cross(dv);
        return new(point, cross.TryGetLengthAndDirection(out var length, out var normal) && length > 1e-9 ? normal : null);
    }

    private static double FacetCrossLength(Point3d[] held, Triangle t)
    {
        var cross = held[t.B].OffsetFrom(held[t.A]).Cross(held[t.C].OffsetFrom(held[t.A]));
        return Math.Sqrt(cross.LengthSquared);
    }

    private static async Task CheckConnectivity(StructuredMeshSag.Result result, bool flipped)
    {
        await Assert.That(result.Grid.Interior).IsEmpty();
        await Assert.That(result.Capped || result.Blocked || result.BoundaryResidual).IsFalse();
        await Assert.That(result.Grid.Triangles.Length).IsEqualTo(2);
        var sides = result.Grid.Triangles.SelectMany(t => Enumerable.Range(0, 3).Select(t.GetSide))
            .GroupBy(side => side).ToDictionary(uses => uses.Key, uses => uses.Count());
        for (var vertex = 0; vertex < 4; vertex++)
            await Assert.That(sides.GetValueOrDefault(Side.Of(vertex, (vertex + 1) % 4))).IsEqualTo(1);
        await Assert.That(sides.Count).IsEqualTo(5);
        await Assert.That(sides.GetValueOrDefault(flipped ? Side.Of(1, 3) : Side.Of(0, 2))).IsEqualTo(2);
    }
}
