namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSurfaceEditingTests
{
    [Test]
    [Arguments("poly", false)]
    [Arguments("rational", true)]
    public async Task Should_match_refinement_extraction_and_both_isocurve_directions(string name, bool rational)
    {
        var source = Sample(rational);
        var native = await LoftCircleMatchingTests.ReadNative();
        var prefix = $"surface-edit-{name}-";
        var (lowerU, upperU) = source.SplitU(.6);
        var (lowerV, upperV) = source.SplitV(.5);
        var extracted = source.Extract(new(.2, .1, .8, .9));
        var pieces = new (string Key, BSplineSurface Surface)[]
        {
            ("refined", source.InsertKnotU(.7, 2).InsertKnotsV([.8, .25])),
            ("split-u-low", lowerU),
            ("split-u-high", upperU),
            ("split-v-low", lowerV),
            ("split-v-high", upperV),
            ("extract", extracted),
        };
        foreach (var (key, result) in pieces)
        {
            await CheckSurface(result, native[prefix + key]);
            await CheckSameGeometry(source, result);
        }
        var alongU = source.CreateIsoCurveAtV(.33);
        var alongV = source.CreateIsoCurveAtU(.6);
        await CheckCurve(alongU, native[prefix + "iso-u"]);
        await CheckCurve(alongV, native[prefix + "iso-v"]);
        foreach (var t in new[] { 0d, .3, .6, .82, 1 })
        {
            await Assert.That(alongU.Evaluate(t).OffsetFrom(source.Evaluate(t, .33)).Length).IsLessThan(1e-13);
            await Assert.That(alongV.Evaluate(t).OffsetFrom(source.Evaluate(.6, t)).Length).IsLessThan(1e-13);
        }
    }

    [Test]
    [Arguments("poly", false)]
    [Arguments("rational", true)]
    public async Task Should_decompose_to_the_pinned_bezier_control_grids(string name, bool rational)
    {
        var source = Sample(rational);
        var native = await LoftCircleMatchingTests.ReadNative();
        var patches = source.DecomposeToBezierPatches();
        await Assert.That(patches.GetLength(0)).IsEqualTo(2);
        await Assert.That(patches.GetLength(1)).IsEqualTo(2);
        for (var u = 0; u < patches.GetLength(0); u++)
            for (var v = 0; v < patches.GetLength(1); v++)
            {
                var patch = patches[u, v];
                await CheckSurface(patch, native[$"surface-edit-{name}-patch-{u}{v}"]);
                await CheckSameGeometry(source, patch);
                await Assert.That(patch.ControlPointCountU).IsEqualTo(source.DegreeU + 1);
                await Assert.That(patch.ControlPointCountV).IsEqualTo(source.DegreeV + 1);
            }
        foreach (var v in new[] { 0d, .27, .5 })
        {
            var a = patches[0, 0].EvaluateWithDerivatives(.4, v);
            var b = patches[1, 0].EvaluateWithDerivatives(.4, v);
            await Assert.That(a.Point.OffsetFrom(b.Point).Length).IsLessThan(1e-13);
            await Assert.That(a.DerivativeU.Subtract(b.DerivativeU).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    [Arguments("poly", false)]
    [Arguments("rational", true)]
    public async Task Should_match_elevation_removal_decisions_and_local_row_residuals(string name, bool rational)
    {
        var source = Sample(rational);
        var native = await LoftCircleMatchingTests.ReadNative();
        var prefix = $"surface-edit-{name}-";
        var elevatedU = source.ElevateDegreeU(4);
        var elevatedV = source.ElevateDegreeV(4);
        var (restored, removed) = elevatedU.InsertKnotU(.7, 2).RemoveKnotU(.7, 1e-9, 3);
        var (genuine, genuineCount) = source.RemoveKnotU(.4, 1e-12);
        await CheckSurface(elevatedU, native[prefix + "elevated-u"]);
        await CheckSurface(elevatedV, native[prefix + "elevated-v"]);
        await CheckSurface(restored, native[prefix + "restored"]);
        await CheckSameGeometry(source, restored);
        await Assert.That(removed).IsEqualTo((int)native[prefix + "removals"][0]);
        await Assert.That(genuineCount).IsEqualTo((int)native[prefix + "removals"][1]);
        await Assert.That(ReferenceEquals(genuine, source)).IsTrue();

        var errors = native[prefix + "residuals"];
        var u = source.EstimateKnotRemovalResidual(SurfaceParameterAxis.U, .4, 1..3);
        var v = source.EstimateKnotRemovalResidual(SurfaceParameterAxis.V, .5);
        var refined = source.InsertKnotU(.7);
        var redundant = refined.EstimateKnotRemovalResidual(SurfaceParameterAxis.U, .7);
        await Assert.That(u).IsEqualTo(errors[0]).Within(1e-12);
        await Assert.That(v).IsEqualTo(errors[1]).Within(1e-12);
        await Assert.That(redundant).IsEqualTo(errors[2]).Within(1e-12);
        await Assert.That(u).IsGreaterThan(1e-6);
        await Assert.That(redundant).IsLessThan(1e-12);
        await Assert.That(source.EstimateKnotRemovalResidual(SurfaceParameterAxis.U, .4, 0..0)).IsEqualTo(0);
    }

    [Test]
    public async Task Should_match_constrained_and_unconstrained_knot_removal()
    {
        var source = Sample(rational: false);
        var refined = source.InsertKnotsU([.2, .7, .7]).InsertKnotsV([.25, .8]);
        var native = await LoftCircleMatchingTests.ReadNative();
        var protectedResult = refined.RemoveKnots(1e-9, protectedKnotsU: [0, 0, .2, .7], protectedKnotsV: [0, .8, 1]);
        var all = refined.RemoveKnots(1e-9);
        await CheckSurface(protectedResult.Surface, native["surface-edit-protected"]);
        await CheckSurface(all.Surface, native["surface-edit-unconstrained"]);
        await Assert.That(protectedResult.RemovedU).IsEqualTo(0);
        await Assert.That(protectedResult.RemovedV).IsEqualTo(1);
        await Assert.That(all.RemovedU).IsEqualTo(3);
        await Assert.That(all.RemovedV).IsEqualTo(2);
        await CheckSameGeometry(source, all.Surface);
    }

    [Test]
    [Arguments("both")]
    [Arguments("u")]
    [Arguments("v")]
    [Arguments("near")]
    public async Task Should_match_native_compatibility_with_mixed_degrees_domains_and_weights(string scenario)
    {
        var first = Sample(rational: false);
        var second = scenario == "near" ? Sample(rational: false, knot: .4 + 4e-9) : Partner();
        var compatible = scenario switch
        {
            "u" => BSplineSurface.MakeCompatible([first, second], SurfaceParameterAxis.U),
            "v" => BSplineSurface.MakeCompatible([first, second], SurfaceParameterAxis.V),
            _ => BSplineSurface.MakeCompatible([first, second]),
        };
        var native = await LoftCircleMatchingTests.ReadNative();
        await CheckSurface(compatible[0], native[$"surface-edit-compatible-{scenario}-0"]);
        await CheckSurface(compatible[1], native[$"surface-edit-compatible-{scenario}-1"]);
        if (scenario != "v")
            await Assert.That(compatible[0].KnotsU.SequenceEqual(compatible[1].KnotsU)).IsTrue();
        if (scenario != "u")
            await Assert.That(compatible[0].KnotsV.SequenceEqual(compatible[1].KnotsV)).IsTrue();
        await Assert.That(first.Weights.IsEmpty).IsTrue();
        if (scenario == "near")
        {
            await Assert.That(first.KnotsU[4]).IsEqualTo(.4);
            await Assert.That(second.KnotsU[4]).IsEqualTo(.4 + 4e-9);
            await Assert.That(compatible[0].KnotsU[4]).IsEqualTo(.4 + 2e-9).Within(1e-16);
            var exact = BSplineSurface.MakeCompatible([first, second], knotTolerance: 0);
            await Assert.That(exact[0].KnotsU.Contains(.4) && exact[0].KnotsU.Contains(.4 + 4e-9)).IsTrue();
        }
        else
        {
            await Assert.That(compatible[0].Weights.ToArray().All(weight => weight == 1)).IsTrue();
            await Assert.That(second.DomainU).IsEqualTo((2d, 5d));
            await Assert.That(second.DomainV).IsEqualTo((-2d, 2d));
            await CheckSameGeometry(second.Reparameterize(compatible[1].ActiveSurfaceBounds), compatible[1]);
        }
    }

    [Test]
    public async Task Should_decompose_unclamped_domains_and_refuse_invalid_operations()
    {
        Point3d[] points = [new(0, 0, 0), new(0, 1, 1), new(0, 2, 0), new(1, 0, 2), new(1, 1, 0),
            new(1, 2, 1), new(2, 0, 0), new(2, 1, 3), new(2, 2, 0)];
        var source = BSplineSurface.CreateUnclamped(2, 1, points, [0, 1, 2, 3, 4, 5], [0, 0, .4, 1, 1]);
        var patches = source.DecomposeToBezierPatches();
        await Assert.That(patches.GetLength(0)).IsEqualTo(1);
        await Assert.That(patches.GetLength(1)).IsEqualTo(2);
        await CheckSameGeometry(source, patches[0, 0]);
        await CheckSameGeometry(source, patches[0, 1]);
        var native = await LoftCircleMatchingTests.ReadNative();
        await Assert.That(native["surface-edit-refusals"].All(value => value == 1)).IsTrue();
        var sample = Sample(rational: false);
        await Assert.That(() => sample.InsertKnotU(0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sample.InsertKnotU(.4, 3)).Throws<ArgumentException>();
        await Assert.That(() => sample.Extract(new(.5, 0, .5, 1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sample.EstimateKnotRemovalResidual(SurfaceParameterAxis.V, .5, 0..10))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineSurface.MakeCompatible([])).Throws<ArgumentException>();
    }

    private static BSplineSurface Sample(bool rational, double knot = .4)
    {
        var points = new Point3d[20];
        var weights = rational ? new double[20] : [];
        for (var i = 0; i < 5; i++)
            for (var j = 0; j < 4; j++)
            {
                var index = i * 4 + j;
                points[index] = new(i, j, Math.Sin(i * .7 - j * .3));
                if (rational)
                    weights[index] = 1 + (i + 2 * j) % 5 / 4d;
            }
        return new(3, 2, points, [0, 0, 0, 0, knot, 1, 1, 1, 1], [0, 0, 0, .5, 1, 1, 1], weights);
    }

    private static BSplineSurface Partner()
    {
        var points = new Point3d[12];
        var weights = new double[12];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 3; j++)
            {
                points[i * 3 + j] = new(i, j, 1 + i * i * .2 - j * .4);
                weights[i * 3 + j] = 1 + (i + j) % 3 / 4d;
            }
        return new(2, 1, points, [2, 2, 2, 3.5, 5, 5, 5], [-2, -2, 0, 2, 2], weights);
    }

    private static async Task CheckSurface(BSplineSurface surface, double[] native)
    {
        await Assert.That(surface.DegreeU).IsEqualTo((int)native[0]);
        await Assert.That(surface.DegreeV).IsEqualTo((int)native[1]);
        await Assert.That(surface.KnotsU.Length).IsEqualTo((int)native[2]);
        await Assert.That(surface.KnotsV.Length).IsEqualTo((int)native[3]);
        await Assert.That(surface.Weights.IsEmpty).IsEqualTo(native[4] == 0);
        var index = 5;
        for (var i = 0; i < surface.KnotsU.Length; i++)
            await Assert.That(surface.KnotsU[i]).IsEqualTo(native[index++]).Within(1e-14);
        for (var i = 0; i < surface.KnotsV.Length; i++)
            await Assert.That(surface.KnotsV[i]).IsEqualTo(native[index++]).Within(1e-14);
        for (var i = 0; i < surface.ControlPoints.Length; i++)
        {
            var weight = surface.Weights.IsEmpty ? 1 : surface.Weights[i];
            await Assert.That(surface.ControlPoints[i].OffsetFrom(ReadPoint(native, index)).Length).IsLessThan(1e-10);
            await Assert.That(weight).IsEqualTo(native[index + 3]).Within(1e-11);
            index += 4;
        }
        var chart = surface.ActiveSurfaceBounds;
        foreach (var u in new[] { 0d, .23, .62, 1 })
            foreach (var v in new[] { 0d, .29, .78, 1 })
            {
                await Assert.That(surface.Evaluate(chart.U.Evaluate(u), chart.V.Evaluate(v)).OffsetFrom(ReadPoint(native, index)).Length)
                    .IsLessThan(1e-10);
                index += 3;
            }
        await Assert.That(index).IsEqualTo(native.Length);
    }

    private static async Task CheckCurve(BSplineCurve curve, double[] native)
    {
        await Assert.That(curve.Degree).IsEqualTo((int)native[0]);
        await Assert.That(curve.Knots.SequenceEqual(native.AsSpan(2, (int)native[1]))).IsTrue();
        var index = 2 + curve.Knots.Length;
        for (var i = 0; i < curve.ControlPoints.Length; i++)
        {
            var weight = curve.Weights.IsEmpty ? 1 : curve.Weights[i];
            await Assert.That(curve.ControlPoints[i].OffsetFrom(ReadPoint(native, index)).Length).IsLessThan(1e-11);
            await Assert.That(weight).IsEqualTo(native[index + 3]).Within(1e-11);
            index += 4;
        }
        await Assert.That(index).IsEqualTo(native.Length);
    }

    private static async Task CheckSameGeometry(BSplineSurface source, BSplineSurface result)
    {
        var chart = result.ActiveSurfaceBounds;
        foreach (var u in new[] { 0d, .28, .51, .73, 1 })
            foreach (var v in new[] { 0d, .31, .54, .79, 1 })
            {
                var a = chart.U.Evaluate(u);
                var b = chart.V.Evaluate(v);
                await Assert.That(result.Evaluate(a, b).OffsetFrom(source.Evaluate(a, b)).Length).IsLessThan(1e-11);
            }
    }

    private static Point3d ReadPoint(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);
}
