namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSideMeasureTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d Inset = new(.25, .2, .75, .8);
    private static readonly Bounds2d FirstHalf = new(0, 0, .5, 1);
    private static readonly Bounds2d SecondHalf = new(.5, 0, 1, 1);

    [Test]
    [Arguments("plane", 2.4)]
    [Arguments("quarter", 2.8284271247461903)]
    [Arguments("half", 4)]
    [Arguments("pole", 0)]
    [Arguments("axis", 1.8)]
    public async Task Should_match_native_control_hull_diameter_bounds(string name, double analytic)
    {
        var row = (await Native())[$"diameter-{name}"];
        var (surface, box, side) = name switch
        {
            "plane" => (Plane(), Inset, SurfaceBoundarySides.MinimumU),
            "quarter" => (Arc(), Unit, SurfaceBoundarySides.MinimumV),
            "half" => (Arc(half: true), Unit, SurfaceBoundarySides.MinimumV),
            "pole" => (Arc(pole: true), Unit, SurfaceBoundarySides.MaximumV),
            _ => (Arc(), Inset, SurfaceBoundarySides.MaximumU),
        };
        var result = surface.GetSideDiameter(side, box);
        // Analytic values are themselves rounded, and a rational arc uses stored double weights.
        await Assert.That(result.Lower).IsLessThanOrEqualTo(analytic + 1e-14);
        await Assert.That(result.Upper).IsGreaterThanOrEqualTo(analytic - 1e-14);
        await Assert.That(result.Lower).IsEqualTo(row[0]).Within(1e-9);
        await Assert.That(result.Upper).IsEqualTo(row[1]).Within(1e-9);
        if (name == "pole")
            await Assert.That(result.Upper).IsLessThan(1e-10);
    }

    [Test]
    [Arguments("plane-u")]
    [Arguments("plane-v")]
    [Arguments("empty")]
    [Arguments("arc-coarse")]
    [Arguments("arc-fine")]
    [Arguments("arc-backward")]
    [Arguments("conic")]
    [Arguments("short-far")]
    public async Task Should_enclose_the_same_across_side_length_as_solidcore(string name)
    {
        var row = (await Native())[$"length-{name}"];
        var (surface, box, side, tolerance, analytic) = LengthCase(name);
        var result = surface.GetLengthAcrossSide(side, box, tolerance);
        await Assert.That(result.Converged).IsEqualTo(row[4] == 1);
        await Assert.That(result.Lower).IsLessThanOrEqualTo(analytic + 1e-14);
        await Assert.That(result.Upper).IsGreaterThanOrEqualTo(analytic - 1e-14);
        await Assert.That(result.Lower).IsLessThanOrEqualTo(row[1]);
        await Assert.That(result.Upper).IsGreaterThanOrEqualTo(row[0]);
        await Assert.That(result.Truncation).IsLessThanOrEqualTo(analytic * tolerance + 1e-14);
        await Assert.That(result.Upper - result.Lower).IsLessThanOrEqualTo((row[1] - row[0]) * 4 + 1e-12);
        if (name == "short-far")
        {
            await Assert.That(result.Upper - result.Lower).IsLessThan(1e-14);
            await Assert.That(result.Resolution).IsGreaterThan(1e-10);
        }
    }

    [Test]
    public async Task Should_tighten_a_rational_arc_and_refuse_invalid_measurements()
    {
        var arc = Arc(half: true);
        var coarse = arc.GetLengthAcrossSide(SurfaceBoundarySides.MaximumU, FirstHalf, 1e-4);
        var fine = arc.GetLengthAcrossSide(SurfaceBoundarySides.MaximumU, FirstHalf, 1e-8);
        await Assert.That(fine.Upper - fine.Lower).IsLessThan((coarse.Upper - coarse.Lower) / 100);
        await Assert.That(() => arc.GetSideDiameter(SurfaceBoundarySides.All)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => arc.GetSideDiameter(SurfaceBoundarySides.MaximumU, new(0, 0, 1.00001, 1)))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => arc.GetLengthAcrossSide(SurfaceBoundarySides.MaximumU, FirstHalf, 0))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static (BSplineSurface Surface, Bounds2d Box, SurfaceBoundarySides Side, double Tolerance, double Analytic)
        LengthCase(string name)
    {
        var conic = Tensor([new(0, 0, 1), new(1, 1, 10), new(2, 0, 1)], [0, 0, 0, 1, 1, 1], 2, 1, true);
        return name switch
        {
            "plane-u" => (Plane(), Inset, SurfaceBoundarySides.MaximumU, 1e-9, .75),
            "plane-v" => (Plane(), Inset, SurfaceBoundarySides.MinimumV, 1e-9, .8),
            "empty" => (Plane(), Unit, SurfaceBoundarySides.MinimumU, 1e-9, 0),
            "arc-coarse" => (Arc(half: true), FirstHalf, SurfaceBoundarySides.MaximumU, 1e-4, Math.PI),
            "arc-fine" => (Arc(half: true), FirstHalf, SurfaceBoundarySides.MaximumU, 1e-8, Math.PI),
            "arc-backward" => (Arc(half: true), SecondHalf, SurfaceBoundarySides.MinimumU, 1e-7, Math.PI),
            "conic" => (conic, new(0, 0, .25, 1), SurfaceBoundarySides.MaximumU, 1e-8,
                conic.CreateIsoCurveAtV(.5).GetArcLength(new(.25, 1), 1e-12)),
            "short-far" => (Tensor([new(1e6 - 100, 0, 1), new(1e6, 0, 1), new(1e6 + .00002, 0, 1)],
                [0, 0, .5, 1, 1], 1, 1, false), FirstHalf, SurfaceBoundarySides.MaximumU, 1e-8, (1e6 + .00002) - 1e6),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static BSplineSurface Plane() => Tensor([new(0, 0, 1), new(3, 0, 1)], [0, 0, 1, 1], 1, 4, false);

    private static BSplineSurface Arc(bool half = false, bool pole = false)
    {
        var w = Math.Sqrt(.5);
        return half
            ? Tensor([new(2, 0, 1), new(2, 2, w), new(0, 2, 1), new(-2, 2, w), new(-2, 0, 1)],
                [0, 0, 0, .5, .5, 1, 1, 1], 2, 3, true, pole)
            : Tensor([new(2, 0, 1), new(2, 2, w), new(0, 2, 1)], [0, 0, 0, 1, 1, 1], 2, 3, true, pole);
    }

    private static BSplineSurface Tensor(ReadOnlySpan<Point3d> profile, double[] knots, int degree, double height,
        bool circular, bool pole = false)
    {
        var controls = new Point3d[2 * profile.Length];
        var weights = circular ? new double[controls.Length] : [];
        for (var i = 0; i < profile.Length; i++)
        {
            var (x, y, w) = profile[i];
            controls[2 * i] = new(x, y, 0);
            controls[2 * i + 1] = pole ? new(0, 0, height) : circular ? new(x, y, height) : new(x, y + height, 0);
            if (circular)
                weights[2 * i] = weights[2 * i + 1] = w;
        }
        return new(degree, 1, controls, knots, [0, 0, 1, 1], weights);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("surface_side_measures", "TEDTOOLKIT_SURFACE_SIDE_MEASURES_REFERENCE");
}
