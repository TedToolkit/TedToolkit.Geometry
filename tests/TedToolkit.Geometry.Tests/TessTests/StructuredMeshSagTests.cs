using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class StructuredMeshSagTests
{
    [Test]
    [Arguments("curved")]
    [Arguments("settled")]
    [Arguments("budget")]
    [Arguments("flip-left")]
    [Arguments("flip-right")]
    [Arguments("held")]
    [Arguments("pole")]
    public async Task Should_match_native_refinement_and_keep_the_authored_boundary(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("structured_mesh_sag", "TEDTOOLKIT_STRUCTURED_MESH_SAG_REFERENCE");
        var row = observations[name];
        var index = 0;
        var tolerance = Next();
        var budget = ReadInt();
        var flip = ReadInt() == 1;
        var boundary = new Point2d[ReadInt()];
        var held = new Point3d[boundary.Length];
        var collapsed = new (bool U, bool V)[boundary.Length];
        for (var i = 0; i < boundary.Length; i++)
        {
            boundary[i] = new(Next(), Next());
            held[i] = new(Next(), Next(), Next());
            collapsed[i] = (ReadInt() == 1, ReadInt() == 1);
        }
        var baseTriangles = new PlanarTriangulation.ChartTriangle[ReadInt()];
        for (var i = 0; i < baseTriangles.Length; i++)
            baseTriangles[i] = ReadTriangle();
        var before = Next();
        var after = Next();
        var missing = ReadInt();
        var capped = ReadInt() == 1;
        var residual = ReadInt() == 1;
        var extra = ReadInt();

        var surface = MakeSurface(name);
        var pole = SurfaceChartPoles.DirectionalClassifier(surface, tolerance, null);
        var poleChecks = new HashSet<(Point2d, SurfaceParameterAxis)>();
        for (var i = 0; i < boundary.Length; i++)
        {
            var p = surface.Evaluate(boundary[i].X, boundary[i].Y);
            if (name != "held")
            {
                await Assert.That(p.OffsetFrom(held[i]).Length).IsLessThanOrEqualTo(4e-14);
                held[i] = p;
            }
            await Assert.That(pole(boundary[i], SurfaceParameterAxis.U)).IsEqualTo(collapsed[i].U);
            await Assert.That(pole(boundary[i], SurfaceParameterAxis.V)).IsEqualTo(collapsed[i].V);
        }
        var sag = new StructuredMeshSag(Sample, (q, axis) =>
        {
            if (!poleChecks.Add((q, axis)))
                throw new InvalidOperationException("The same pole direction was queried twice.");
            return pole(q, axis);
        });
        var initial = new FaceChartGrid([], baseTriangles);

        var start = sag.Measure(boundary, held, initial);
        var result = sag.Apply(boundary, held, initial, tolerance, budget, flip)!;
        var end = sag.Measure(boundary, held, result.Grid);

        await Assert.That(start.Maximum).IsEqualTo(before).Within(2e-13);
        await Assert.That(end.Maximum).IsEqualTo(after).Within(2e-13);
        await Assert.That(end.Unmeasured).IsEqualTo(missing);
        await Assert.That(result.Capped).IsEqualTo(capped);
        await Assert.That(result.BoundaryResidual).IsEqualTo(residual);
        await Assert.That(result.Blocked).IsFalse();
        await Assert.That(result.Grid.Interior.Length).IsEqualTo(extra);
        foreach (var uv in result.Grid.Interior)
        {
            await Assert.That(uv.X).IsEqualTo(Next()).Within(2e-14);
            await Assert.That(uv.Y).IsEqualTo(Next()).Within(2e-14);
        }
        await Assert.That(result.Grid.Triangles.Length).IsEqualTo(ReadInt());
        var uses = new Dictionary<PlanarTriangulation.Side, int>();
        foreach (var triangle in result.Grid.Triangles)
        {
            await Assert.That(triangle).IsEqualTo(ReadTriangle());
            for (var i = 0; i < 3; i++)
            {
                var side = triangle.GetSide(i);
                uses[side] = uses.GetValueOrDefault(side) + 1;
            }
        }
        for (var i = 0; i < boundary.Length; i++)
            await Assert.That(uses[PlanarTriangulation.Side.Of(i, (i + 1) % boundary.Length)]).IsEqualTo(1);
        await Assert.That(uses.Values.Count(count => count == 1)).IsEqualTo(boundary.Length);
        var distinctParameters = boundary.Concat(result.Grid.Interior).Distinct().Count();
        await Assert.That(poleChecks.Count).IsEqualTo(2 * distinctParameters);
        await Assert.That(index).IsEqualTo(row.Length);

        int ReadInt() => (int)Next();
        double Next() => row[index++];
        PlanarTriangulation.ChartTriangle ReadTriangle() => new(ReadInt(), ReadInt(), ReadInt());
        StructuredMeshSag.Sample? Sample(Point2d uv)
        {
            var (p, u, v) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            return new(p, u.Cross(v).TryGetLengthAndDirection(out var length, out var n) && length > 1e-9 ? n : null);
        }
    }

    private static BSplineSurface MakeSurface(string name)
    {
        double[] linear = [0, 0, 1, 1];
        double[] quadratic = [0, 0, 0, 1, 1, 1];
        if (name == "held")
            return new(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], linear, linear);
        if (name == "pole")
        {
            var weight = Math.Sqrt(.5);
            return new(1, 2, [default, default, default, new(1, 0, 2), new(1, 1, 2), new(0, 1, 2)],
                linear, quadratic, [1, weight, 1, 1, weight, 1]);
        }
        var points = new Point3d[9];
        var saddle = name.StartsWith("flip-", StringComparison.Ordinal);
        for (var u = 0; u <= 2; u++)
            for (var v = 0; v <= 2; v++)
            {
                var z = saddle ? 1.1 * u * v * .25 + (u == 2 ? .25 : 0) :
                    (u == 2 ? .9 : 0) + (v == 2 ? .2 : 0);
                points[u * 3 + v] = new(.5 * u, .5 * v, z);
            }
        return new(2, 2, points, quadratic, quadratic);
    }
}
