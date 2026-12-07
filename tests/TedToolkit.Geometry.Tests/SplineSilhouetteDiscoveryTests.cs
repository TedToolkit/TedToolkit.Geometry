namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSilhouetteDiscoveryTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly PlaneProjection3d ViewZ = PlaneProjection3d.Parallel(default, new(0, 0, 1));

    [Test]
    [Arguments("two-rulings")]
    [Arguments("off-centre")]
    [Arguments("restricted")]
    public async Task Should_discover_the_native_branches_without_seeds(string name)
    {
        var native = await SolidCoreReference.ReadObservations("spline_silhouette_discovery", "TEDTOOLKIT_SPLINE_SILHOUETTE_DISCOVERY_REFERENCE");
        var (surface, view, domain) = name switch
        {
            "two-rulings" => (FoldedWall(), ViewZ, Unit),
            "off-centre" => (Bowl(), Eye(.27, .61, .08), Unit),
            _ => (Bowl(), PlaneProjection3d.Parallel(default, new(1, 2, 3)), new Bounds2d(.2, .25, .8, .65)),
        };
        await Assert.That(surface.TryFindSilhouetteBranches(view, Tolerance, .1, out var found, domain)).IsTrue();
        var count = (int)native[$"{name}-count"].Single();
        await Assert.That(found.Length).IsEqualTo(count);
        var options = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true);
        for (var i = 0; i < count; i++)
        {
            var nativeCurve = native[$"{name}-{i}"];
            var matches = found.Where(branch =>
            {
                for (var j = 0; j < nativeCurve.Length; j += 8)
                {
                    var point = new Point3d(nativeCurve[j + 2], nativeCurve[j + 3], nativeCurve[j + 4]);
                    var lifted = new Point3d(nativeCurve[j + 5], nativeCurve[j + 6], nativeCurve[j + 7]);
                    if (branch.Curve.SolvePoint(point, options).Single().Distance > 2 * Tolerance ||
                        branch.Curve.SolvePoint(lifted, options).Single().Distance > 2 * Tolerance)
                        return false;
                }
                return true;
            });
            await Assert.That(matches.Count()).IsEqualTo(1);
        }
        foreach (var branch in found)
            await AssertPair(surface, branch, domain, Tolerance);
        if (name == "off-centre")
        {
            var curve = found.Single().Parameters;
            await Assert.That(curve.Evaluate(curve.DomainStart)).IsEqualTo(curve.Evaluate(curve.DomainEnd));
        }
    }

    [Test]
    public async Task Should_refine_a_small_closed_component_on_a_rational_chart()
    {
        var surface = Bowl([1, 1, 1, 2, 2, 2, 4, 4, 4]);
        var view = Eye(.271, .613, .003);
        const double tolerance = 1e-8;
        await Assert.That(surface.TryFindSilhouetteBranches(view, tolerance, .1, out var found)).IsTrue();
        await Assert.That(found.Length).IsEqualTo(1);
        var result = found.Single();
        await Assert.That(result.Curve.Evaluate(result.Curve.DomainStart)).IsEqualTo(result.Curve.Evaluate(result.Curve.DomainEnd));
        await AssertPair(surface, result, Unit, tolerance);
        for (var j = 0; j <= 16; j++)
        {
            var p = result.Curve.Evaluate(double.Lerp(result.Curve.DomainStart, result.Curve.DomainEnd, j / 16d));
            await Assert.That(double.Hypot(p.X - .271, p.Y - .613)).IsEqualTo(.003).Within(2e-8);
        }
    }

    [Test]
    public async Task Should_keep_one_boundary_iso_and_return_empty_for_a_grazing_patch()
    {
        var viewX = PlaneProjection3d.Parallel(default, new(1, 0, 0));
        var surface = Bowl();
        await Assert.That(surface.TryFindSilhouetteBranches(viewX, Tolerance, .1, out var found)).IsTrue();
        await Assert.That(found.Length).IsEqualTo(1);
        var iso = found.Single().Parameters;
        var first = iso.Evaluate(iso.DomainStart);
        var last = iso.Evaluate(iso.DomainEnd);
        await Assert.That(first.X).IsEqualTo(0d).Within(1e-12);
        await Assert.That(last.X).IsEqualTo(0d).Within(1e-12);
        await Assert.That(Math.Abs(last.Y - first.Y)).IsEqualTo(1d).Within(1e-12);
        var flat = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(flat.TryFindSilhouetteBranches(viewX, Tolerance, .1, out found)).IsTrue();
        await Assert.That(found.Length).IsEqualTo(0);
        await Assert.That(flat.TryFindSilhouetteBranches(ViewZ, Tolerance, .1, out found)).IsTrue();
        await Assert.That(found.Length).IsEqualTo(0);
        await Assert.That(() => surface.TryFindSilhouetteBranches(viewX, Tolerance, .1, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task AssertPair(BSplineSurface surface, SurfaceSilhouetteSegment branch, Bounds2d domain, double tolerance)
    {
        for (var j = 0; j <= 18; j++)
        {
            var t = double.Lerp(branch.Curve.DomainStart, branch.Curve.DomainEnd, j / 18d);
            var uv = branch.Parameters.Evaluate(t);
            await Assert.That(domain.Contains(uv, 1e-13)).IsTrue();
            uv = domain.Clamp(uv);
            var point = surface.Evaluate(uv.X, uv.Y);
            await Assert.That(point.OffsetFrom(branch.Curve.Evaluate(t)).Length).IsLessThan(1.25 * tolerance);
        }
    }

    private static PlaneProjection3d Eye(double u, double v, double radius) =>
        PlaneProjection3d.Perspective(default, default, new(u, v, u * u + v * v - radius * radius));

    private static BSplineSurface FoldedWall() => new(3, 1,
        [default, new(0, 1, 0), new(.0625, 0, 1d / 3), new(.0625, 1, 1d / 3),
         new(-1d / 24, 0, 2d / 3), new(-1d / 24, 1, 2d / 3), new(1d / 48, 0, 1), new(1d / 48, 1, 1)],
        [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Bowl(ReadOnlySpan<double> weights = default) => new(2, 2,
        [new(0, 0, 0), new(0, .5, 0), new(0, 1, 1),
         new(.5, 0, 0), new(.5, .5, 0), new(.5, 1, 1),
         new(1, 0, 1), new(1, .5, 1), new(1, 1, 2)],
        [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
}
