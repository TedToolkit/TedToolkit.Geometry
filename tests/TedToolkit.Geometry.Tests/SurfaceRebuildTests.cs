using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceRebuildTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d Retimed = new(2, -4, 8, 10);

    [Test]
    public async Task Should_enclose_refined_elevated_modified_and_translated_surface_pairs()
    {
        var hill = Hill();
        var refined = hill.InsertKnotsU([.3, .7]);
        var elevated = hill.ElevateDegreeV(5);
        var moved = Hill(raise: true);
        var native = (await CurvatureSampleReference.Read())["surface-deviation-certificate"];
        var bounds = new[] { hill.GetCertifiedDeviationBound(hill), hill.GetCertifiedDeviationBound(refined),
            hill.GetCertifiedDeviationBound(elevated), hill.GetCertifiedDeviationBound(moved),
            Hill(1e9).GetCertifiedDeviationBound(Hill(1e9, true)) };
        await SurfaceControlNetEditTests.CheckValues(bounds, native, 5e-12);
        await Assert.That(bounds[0]).IsEqualTo(0d);
        await Assert.That(bounds[1]).IsLessThan(1e-12);
        await Assert.That(bounds[2]).IsLessThan(1e-12);
        await VerifyGrid(hill, moved, bounds[3]);
    }

    [Test]
    public async Task Should_certify_an_interior_knot_peak_and_very_small_or_large_deviations()
    {
        var knot = new double[] { 0, 0, .5, 1, 1 };
        Point3d[] points = [default, new(0, 1, 0), new(.5, 0, 2), new(.5, 1, 2), new(1, 0, 1), new(1, 1, 1)];
        var jumping = new BSplineSurface(1, 1, points, knot, [0, 0, 1, 1]);
        var flat = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(Unit);
        var jump = jumping.GetCertifiedDeviationBound(flat);
        await Assert.That(jump).IsGreaterThanOrEqualTo(2d);
        await Assert.That(jump).IsLessThan(2 + 1e-12);
        await VerifyGrid(jumping, flat, jump);
        foreach (var size in new[] { double.Epsilon, 1e-250, 1e250 })
        {
            var level = new PlanarSurface3d(new(0, 0, size), new(1, 0, 0), new(0, 1, 0)).CreatePatch(Unit);
            var bound = flat.GetCertifiedDeviationBound(level);
            await Assert.That(bound).IsGreaterThanOrEqualTo(size);
            await Assert.That(bound).IsLessThanOrEqualTo(8 * size);
        }
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_compare_uniform_surface_fits_with_the_pinned_rebuild(bool ownSpace)
    {
        var reference = await CurvatureSampleReference.Read();
        var original = Hill();
        var retimed = original.Reparameterize(Retimed);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(retimed, null);
        var record = BrepConverter.ToRecord(sheet);
        var degree = ownSpace ? 3 : 2;
        var spansV = ownSpace ? 1 : 2;
        var fit = BrepOperations.RebuildSplineSheet(record, degree, degree, 2, spansV, 1);
        var rebuilt = BrepConverter.ToKernel(fit.Sheet!);
        var support = rebuilt.GetSplineSheetControlSurface();
        await Assert.That(support.ActiveSurfaceBounds).IsEqualTo(Unit);
        await Assert.That(rebuilt.Edges.Length).IsEqualTo(sheet.Edges.Length);
        var expected = ownSpace ? "surface-rebuild-own" : "surface-rebuild-coarse";
        await SurfaceControlNetEditTests.CheckValues(SurfaceControlNetEditTests.EncodeNet(support), reference[expected], 8e-12);
        await Assert.That(fit.DeviationBound).IsEqualTo(reference["surface-rebuild-bounds"][ownSpace ? 0 : 1]).Within(5e-12);
        await VerifyGrid(original, support, fit.DeviationBound);

        if (!ownSpace)
        {
            var refused = BrepOperations.RebuildSplineSheet(record, degree, degree, 2, spansV, 1e-6);
            await Assert.That(refused.Sheet).IsNull();
            await Assert.That(refused.DeviationBound).IsEqualTo(fit.DeviationBound);
            await Assert.That(refused.DeviationBound).IsEqualTo(reference["surface-rebuild-bounds"][2]).Within(5e-12);
        }
        else
        {
            await Assert.That(fit.DeviationBound).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_refuse_unsupported_fits_and_keep_constant_lines()
    {
        var refData = (await CurvatureSampleReference.Read())["surface-rebuild-refusals"];
        await SurfaceControlNetEditTests.CheckValues(refData, [1, 1, 1, 1, 1, 1], 0);
        var surface = Hill();
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        var rational = new BSplineSurface(3, 3, surface.ControlPoints, surface.KnotsU, surface.KnotsV, Enumerable.Repeat(1d, 20).ToArray());
        await Assert.That(() => surface.GetCertifiedDeviationBound(rational)).Throws<ArgumentException>();
        await Assert.That(() => surface.GetCertifiedDeviationBound(surface.Reparameterize(Retimed))).Throws<ArgumentException>();
        await Assert.That(() => surface.RebuildUniform(0, 3, 1, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.RebuildUniform(3, 3, 0, 1)).Throws<ArgumentOutOfRangeException>();
        // The archived fifth refusal now follows from the certified bound at the original tolerance.
        var coarse = sheet.RebuildSplineSheet(1, 1, 1, 1, 1d);
        await Assert.That(coarse.Sheet).IsNull();
        await Assert.That(coarse.DeviationBound).IsGreaterThan(1d);
        var accepted = sheet.RebuildSplineSheet(1, 1, 1, 1, 100);
        await Assert.That(accepted.DeviationBound).IsEqualTo(coarse.DeviationBound);
        var patch = accepted.Sheet!.GetSplineSheetControlSurface();
        await Assert.That(patch.ControlPointCountU).IsEqualTo(2);
        await Assert.That(patch.ControlPointCountV).IsEqualTo(2);
        foreach (var u in new[] { 0d, 1d })
            foreach (var v in new[] { 0d, 1d })
                await Assert.That(surface.Evaluate(u, v).OffsetFrom(patch.Evaluate(u, v)).Length).IsLessThan(1e-12);
        await Assert.That(() => sheet.RebuildSplineSheet(3, 3, 1, 1, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.RebuildUniform(3, 3, 500, 500)).Throws<ArgumentException>();
        await Assert.That(() => surface.RebuildUniform(3, 3, 1, 1, new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => surface.GetCertifiedDeviationBound(surface, new(true))).Throws<OperationCanceledException>();
        var constant = new BSplineSurface(1, 1, [new(2, 3, 4), new(2, 3, 4), new(2, 3, 4), new(2, 3, 4)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var rebuilt = constant.RebuildUniform(2, 2, 1, 1);
        await Assert.That(rebuilt.Surface.Evaluate(.2, .3).OffsetFrom(new(2, 3, 4)).Length).IsLessThan(1e-13);
        await Assert.That(rebuilt.DeviationBound).IsLessThan(1e-13);
    }

    private static BSplineSurface Hill(double origin = 0, bool raise = false)
    {
        var points = new Point3d[20];
        for (var i = 0; i < 5; i++)
            for (var j = 0; j < 4; j++)
                points[4 * i + j] = new(origin + i * 2, j * 3, i * j % 3 - .5 * j + (raise && i == 2 && j == 1 ? 1 : 0));
        return new(3, 3, points, [0, 0, 0, 0, .5, 1, 1, 1, 1], [0, 0, 0, 0, 1, 1, 1, 1]);
    }

    private static async Task VerifyGrid(BSplineSurface first, BSplineSurface second, double bound)
    {
        var largest = 0d;
        for (var i = 0; i <= 32; i++)
            for (var j = 0; j <= 32; j++)
                largest = Math.Max(largest, first.Evaluate(i / 32d, j / 32d).OffsetFrom(second.Evaluate(i / 32d, j / 32d)).Length);
        await Assert.That(largest).IsLessThanOrEqualTo(bound + 2e-14);
    }
}
