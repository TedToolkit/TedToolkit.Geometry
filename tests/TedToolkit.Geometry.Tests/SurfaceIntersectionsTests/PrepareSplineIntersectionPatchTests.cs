namespace TedToolkit.Geometry.Tests;

internal sealed class PrepareSplineIntersectionPatchTests
{
    /// <summary>Verifies the active tensor-product net, boundary jets and Bézier cells against pinned SSI clamping.</summary>
    [Test]
    public async Task Should_match_the_native_two_axis_clamping_and_keep_the_clipped_cell_lifts()
    {
        var reference = await SplineImplicitFieldTests.ReadObservations();
        var source = CreateRationalSurface();
        var prepared = SurfaceIntersections.PrepareSplineIntersectionPatch(source);
        var chart = prepared.Surface;
        await Assert.That(chart.ActiveSurfaceBounds).IsEqualTo(source.ActiveSurfaceBounds);
        var net = reference["geom3-clamped-surface-net"];
        var countU = (int)net[0];
        var countV = (int)net[1];
        await Assert.That(chart.KnotsU.SequenceEqual(net.AsSpan(2, countU))).IsTrue();
        await Assert.That(chart.KnotsV.SequenceEqual(net.AsSpan(2 + countU, countV))).IsTrue();
        var at = 2 + countU + countV;
        for (var i = 0; i < chart.ControlPoints.Length; i++, at += 4)
        {
            await Assert.That(chart.ControlPoints[i].OffsetFrom(new(net[at], net[at + 1], net[at + 2])).Length).IsLessThanOrEqualTo(3e-12);
            await Assert.That(chart.Weights[i]).IsEqualTo(net[at + 3]).Within(2e-13);
        }
        await Assert.That(at).IsEqualTo(net.Length);

        var jets = reference["geom3-clamped-surface-jet"];
        for (var index = 0; index < jets.Length; index += 11)
        {
            var u = jets[index];
            var v = jets[index + 1];
            await CheckJet(chart, u, v, jets, index + 2);
            await CheckJet(source, u, v, jets, index + 2);
        }

        var cells = prepared.Pieces.ToArray();
        var nativeCells = reference["geom3-unclamped-bezier-cells"];
        await Assert.That(cells.Length).IsEqualTo((int)nativeCells[0]);
        var column = 1;
        foreach (var cell in cells)
        {
            var s = cell.Surface;
            var domain = s.ActiveSurfaceBounds;
            await Assert.That(domain).IsEqualTo(new Bounds2d(nativeCells[column], nativeCells[column + 1],
                nativeCells[column + 2], nativeCells[column + 3]));
            await Assert.That(cell.ContinuesAfterU).IsEqualTo(nativeCells[column + 4] == 1);
            await Assert.That(cell.ContinuesAfterV).IsEqualTo(nativeCells[column + 5] == 1);
            column += 6;
            for (var i = 0; i < s.ControlPoints.Length; i++, column += 4)
            {
                var w = s.Weights[i];
                var h = s.ControlPoints[i].OffsetFrom(default).Scale(w);
                await Assert.That(h.Subtract(new(nativeCells[column], nativeCells[column + 1], nativeCells[column + 2])).Length)
                    .IsLessThanOrEqualTo(3e-12);
                await Assert.That(w).IsEqualTo(nativeCells[column + 3]).Within(2e-13);
            }
            foreach (var fraction in new Point2d[] { new(0, 0), new(.31, .72), new(1, 1) })
            {
                var uv = domain.Evaluate(fraction.X, fraction.Y);
                await CheckJet(s, uv.X, uv.Y, nativeCells, column);
                column += 9;
            }
        }
        await Assert.That(column).IsEqualTo(nativeCells.Length);
    }

    /// <summary>Verifies that seam and pole metadata comes from the active boundaries that the tracer evaluates.</summary>
    [Test]
    [Arguments("geom3-false-outer-seam", false, false)]
    [Arguments("geom3-exposed-pole", true, false)]
    [Arguments("geom3-exposed-seam", false, true)]
    public async Task Should_classify_the_exposed_active_boundaries(string name, bool pole, bool seam)
    {
        var native = (await SplineImplicitFieldTests.ReadObservations())[name];
        var original = CreateBoundarySurface(name);
        var prepared = SurfaceIntersections.PrepareSplineIntersectionPatch(original);
        var actualSeam = prepared.ClosedDirections.HasFlag(SurfaceSeamDirections.U);
        await Assert.That(actualSeam).IsEqualTo(seam);
        await Assert.That(actualSeam).IsEqualTo(native[3] == 1);
        await Assert.That(prepared.ClosedDirections.HasFlag(SurfaceSeamDirections.V)).IsEqualTo(native[4] == 1);
        await Assert.That(prepared.CollapsedSides).IsEqualTo(pole ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.None);
        await Assert.That(pole).IsEqualTo(native[5] == 1);
        var at = 6;
        foreach (var cell in prepared.Pieces.ToArray())
        {
            await Assert.That(cell.ContinuesAfterU).IsEqualTo(native[at++] == 1);
            await Assert.That(cell.ContinuesAfterV).IsEqualTo(native[at++] == 1);
        }
        await Assert.That(at).IsEqualTo(native.Length);

        var s = original.ActiveSurfaceBounds.U;
        var t = original.ActiveSurfaceBounds.V;
        for (var i = 0; i <= 8; i++)
        {
            var v = t.Evaluate(i / 8d);
            var left = original.Evaluate(s.Min, v);
            var right = original.Evaluate(s.Max, v);
            await Assert.That(left.OffsetFrom(prepared.Surface.Evaluate(s.Min, v)).Length).IsLessThanOrEqualTo(2e-13);
            await Assert.That(right.OffsetFrom(prepared.Surface.Evaluate(s.Max, v)).Length).IsLessThanOrEqualTo(2e-13);
            await Assert.That(left.OffsetFrom(right).Length <= 2e-13).IsEqualTo(seam);
            if (pole)
                await Assert.That(left.OffsetFrom(original.Evaluate(s.Min, t.Min)).Length).IsLessThanOrEqualTo(2e-13);
        }
    }

    private static async Task CheckJet(BSplineSurface surface, double u, double v, double[] reference, int at)
    {
        var (point, du, dv) = surface.EvaluateWithDerivatives(u, v);
        await Assert.That(point.OffsetFrom(new(reference[at], reference[at + 1], reference[at + 2])).Length)
            .IsLessThanOrEqualTo(3e-12);
        await Assert.That(du.Subtract(new(reference[at + 3], reference[at + 4], reference[at + 5])).Length)
            .IsLessThanOrEqualTo(3e-11);
        await Assert.That(dv.Subtract(new(reference[at + 6], reference[at + 7], reference[at + 8])).Length)
            .IsLessThanOrEqualTo(3e-11);
    }

    private static BSplineSurface CreateRationalSurface()
    {
        var points = new Point3d[7 * 5];
        var weights = new double[points.Length];
        for (var u = 0; u < 7; u++)
        for (var v = 0; v < 5; v++)
        {
            var at = u * 5 + v;
            points[at] = new(.7 * u + .1 * v, -.2 * u + .3 * v, .05 * u * v + .04 * u * u - .02 * v * v);
            weights[at] = .55 + (3 * u + 2 * v) % 7 * .16;
        }
        return BSplineSurface.CreateUnclamped(3, 2, points, [-2, -.5, .2, .2, .65, .65, 1.1, 1.6, 1.6, 2.7, 4],
            [-1, -.25, 0, .4, .8, 1.2, 1.8, 2.3], weights);
    }

    private static BSplineSurface CreateBoundarySurface(string name)
    {
        var points = new Point3d[8];
        for (var v = 0; v < 2; v++)
        {
            Point3d[] row = name switch
            {
                "geom3-exposed-pole" => [new(0, -v, 0), new(0, v, 0), new(1, v, .2), new(2, v, .5)],
                "geom3-exposed-seam" => [new(-1, v, 0), new(1, v, 0), new(2, v, .5), new(-2, v, -.5)],
                _ => [new(0, v, 0), new(2, v, .4), new(-2, v, 1.5), new(0, v, 0)],
            };
            for (var u = 0; u < 4; u++)
                points[2 * u + v] = row[u];
        }
        return BSplineSurface.CreateUnclamped(2, 1, points, [-2, -1, 0, 1, 2, 3, 4], [0, 0, 1, 1]);
    }
}
