namespace TedToolkit.Geometry.Tests;

internal sealed class RationalTensorBasisTests
{
    [Test]
    [Arguments("point", .35, .4, 0, 0, SplineKnotSide.Right, SplineKnotSide.Right)]
    [Arguments("mixed-fifth", .75, 1.4, 3, 2, SplineKnotSide.Right, SplineKnotSide.Right)]
    [Arguments("knot-left", .45, .6, 2, 2, SplineKnotSide.Left, SplineKnotSide.Left)]
    [Arguments("knot-right", .45, .6, 2, 2, SplineKnotSide.Right, SplineKnotSide.Right)]
    [Arguments("clamped", -.5, 4d, 1, 1, SplineKnotSide.Left, SplineKnotSide.Right)]
    [Arguments("poly-fifth", .2, .8, 1, 4, SplineKnotSide.Right, SplineKnotSide.Right)]
    public async Task Should_match_pinned_rows_and_their_application(string label, double u, double v, int du, int dv,
        SplineKnotSide sideU, SplineKnotSide sideV)
    {
        var native = await FormFillTests.ReadNative();
        var (basis, points) = CreateBasis(polynomial: label == "poly-fifth");
        var term = new TensorBasisTerm(17, 17, 31);
        var destination = new TensorBasisTerm[basis.RowLength + 1];
        destination[^1] = term;
        basis.WriteRow(new(u, v), du, dv, destination, sideU, sideV);
        await Assert.That(destination[^1]).IsEqualTo(term);
        var row = destination[..^1];
        await SplineSpaceTests.Match(row.SelectMany(t => new[] { (double)t.UIndex, t.VIndex, t.Coefficient }).ToArray(),
            native[$"row-{label}"], label);
        await SplineSpaceTests.Match(Values(basis.Apply(points, row)), native[$"applied-{label}"], "native applied row");
        await Assert.That(row.Sum(t => t.Coefficient)).IsEqualTo(du == 0 && dv == 0 ? 1 : 0).Within(2e-8);
        if (label == "poly-fifth")
            await Assert.That(row.All(t => t.Coefficient == 0)).IsTrue();
    }

    [Test]
    public async Task Should_share_fixed_weights_with_coordinate_solves_and_match_the_directed_normal()
    {
        var native = await FormFillTests.ReadNative();
        var (basis, points) = CreateBasis();
        await Assert.That(basis.TryGetWeight(1, 2, out var a) && basis.TryGetWeight(4, 0, out _)).IsTrue();
        basis.TryGetWeight(4, 0, out var b);
        await SplineSpaceTests.Match([a, b], native["weights"], "retained weights");
        var uv = new Point2d(.53, .7);
        await Assert.That(basis.TryEvaluateNormal(points, uv, out var normal)).IsTrue();
        await SplineSpaceTests.Match(Values(normal), native["normal"], "native directed normal");
        var homogeneous = new HomogeneousPoint3d[points.Length];
        for (var i = 0; i < basis.U.ControlCount; i++)
        for (var j = 0; j < basis.V.ControlCount; j++)
        {
            basis.TryGetWeight(i, j, out var weight);
            var index = i * basis.V.ControlCount + j;
            homogeneous[index] = HomogeneousPoint3d.FromCartesian(points[index], weight);
        }
        var surface = new HomogeneousBSplineSurface(basis.U.Degree, basis.V.Degree, homogeneous, basis.U.Knots, basis.V.Knots);
        var (position, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
        await SplineSpaceTests.Match(Values(basis.Apply(points, basis.EvaluateRow(uv))), Values(position.OffsetFrom(default)), "surface point");
        await SplineSpaceTests.Match(Values(basis.Apply(points, basis.EvaluateRow(uv, 1))), Values(du), "surface U partial");
        await SplineSpaceTests.Match(Values(basis.Apply(points, basis.EvaluateRow(uv, 0, 1))), Values(dv), "surface V partial");
        var changed = points.Select(p => p.Along(new(8, 7, 6), 1)).ToArray();
        await SplineSpaceTests.Match(Values(basis.Apply(changed, basis.EvaluateRow(uv, 1))), Values(du), "translated coordinate row");
    }

    [Test]
    public async Task Should_refuse_malformed_rows_excess_order_and_nearly_singular_normals()
    {
        var native = await FormFillTests.ReadNative();
        await Assert.That(native["tensor-refusals"].All(x => x == 1)).IsTrue();
        var (basis, points) = CreateBasis();
        var tiny = points.Select(p => default(Point3d).Along(p.OffsetFrom(default), 1e-8)).ToArray();
        await Assert.That(basis.TryEvaluateNormal(tiny, new(.53, .7), out _)).IsFalse();
        await Assert.That(() => basis.EvaluateRow(new(.5, .5), 3, 3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => basis.EvaluateRow(new(double.PositiveInfinity, .5))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => basis.Apply(points, [new(5, 0, 1)])).Throws<ArgumentException>();
        await Assert.That(() => basis.Apply(points[..19], [new(0, 0, 1)])).Throws<ArgumentException>();
        await Assert.That(basis.TryGetWeight(0, 4, out _)).IsFalse();
        await Assert.That(() => new RationalTensorBasis(basis.U, basis.V, new double[18])).Throws<ArgumentException>();
        await Assert.That(() => basis.WriteRow(new(.5, .5), 0, 0, new TensorBasisTerm[basis.RowLength - 1])).Throws<ArgumentException>();
    }

    private static (RationalTensorBasis Basis, Point3d[] Points) CreateBasis(bool polynomial = false)
    {
        var u = new SplineSpace(2, [0, 0, 0, .45, .45, 1, 1, 1]);
        var v = SplineSpace.WithBreaks(2, [-1, .6, 2]);
        var weights = new double[u.ControlCount * v.ControlCount];
        var points = new Point3d[weights.Length];
        for (var i = 0; i < u.ControlCount; i++)
        for (var j = 0; j < v.ControlCount; j++)
        {
            weights[i * v.ControlCount + j] = polynomial ? 1 : 1 + .1 * ((i + 2 * j) % 4);
            points[i * v.ControlCount + j] = new(i, j, .11 * i * j + .04 * j * j);
        }
        var basis = new RationalTensorBasis(u, v, weights);
        Array.Fill(weights, 99);
        return (basis, points);
    }

    private static double[] Values(Vector3d vector) => [vector.X, vector.Y, vector.Z];
}
