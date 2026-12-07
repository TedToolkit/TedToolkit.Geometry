namespace TedToolkit.Geometry.Tests;

internal sealed class HomogeneousSurfaceEditingTests
{
    [Test]
    public async Task Should_match_pinned_refinement_rectangular_extraction_and_split_nets()
    {
        var source = Sample();
        var native = await LoftCircleMatchingTests.ReadNative();
        var refined = source.InsertKnots(SurfaceParameterAxis.U, [.73, .4]).InsertKnots(SurfaceParameterAxis.V, [.25]);
        var (lowerU, upperU) = source.Split(SurfaceParameterAxis.U, .62);
        var (lowerV, upperV) = source.Split(SurfaceParameterAxis.V, .55);
        var cropped = source.Extract(new(.17, .1, .89, .8));
        foreach (var (key, edit) in new[] { ("refined", refined), ("split-u-lower", lowerU), ("split-u-upper", upperU),
                     ("split-v-lower", lowerV), ("split-v-upper", upperV), ("extract", cropped) })
        {
            await CheckSurface(edit, native["homogeneous-edit-" + key]);
            await CheckSameImage(source, edit);
        }
        await Assert.That(source.ControlPoints.ToArray().Any(point => point.Weight == 0 && point.Numerator.Length > 0)).IsTrue();
        await Assert.That(source.ControlPoints.ToArray().Any(point => point.Weight < 0)).IsTrue();
    }

    [Test]
    public async Task Should_match_pinned_elevation_and_decomposition_without_projecting_weights()
    {
        var source = Sample();
        var native = await LoftCircleMatchingTests.ReadNative();
        var uElevated = source.ElevateDegree(SurfaceParameterAxis.U, 4);
        var vElevated = source.ElevateDegree(SurfaceParameterAxis.V, 3);
        await CheckSurface(uElevated, native["homogeneous-edit-elevate-u"]);
        await CheckSurface(vElevated, native["homogeneous-edit-elevate-v"]);
        await CheckSameImage(source, uElevated);
        await CheckSameImage(source, vElevated);

        var patches = source.DecomposeToBezierPatches();
        await Assert.That(patches.GetLength(0)).IsEqualTo(2);
        await Assert.That(patches.GetLength(1)).IsEqualTo(2);
        for (var u = 0; u < patches.GetLength(0); u++)
            for (var v = 0; v < patches.GetLength(1); v++)
            {
                var patch = patches[u, v];
                await CheckSurface(patch, native[$"homogeneous-edit-patch-{u}{v}"]);
                await CheckSameImage(source, patch);
            }
    }

    [Test]
    public async Task Should_match_both_pinned_isocurve_directions_and_their_four_coordinate_images()
    {
        var source = Sample();
        var native = await LoftCircleMatchingTests.ReadNative();
        foreach (var (key, axis, value) in new[] { ("fixed-u", SurfaceParameterAxis.U, .63),
                     ("fixed-v", SurfaceParameterAxis.V, .33), ("fixed-boundary", SurfaceParameterAxis.U, 0d) })
        {
            var curve = source.CreateIsoCurve(axis, value);
            var row = native["homogeneous-edit-" + key];
            await Assert.That(curve.Degree).IsEqualTo((int)row[0]);
            await Assert.That(curve.Knots.SequenceEqual(row.AsSpan(2, (int)row[1]))).IsTrue();
            await CheckControls(curve.ControlPoints.ToArray(), row, 2 + curve.Knots.Length);
            foreach (var t in new[] { 0d, .22, .55, .74, 1 })
            {
                var surfaceValue = axis == SurfaceParameterAxis.U ? source.EvaluateHomogeneous(value, t) : source.EvaluateHomogeneous(t, value);
                await Assert.That(Distance(curve.EvaluateHomogeneous(t), surfaceValue)).IsLessThan(1e-13);
            }
        }
    }

    [Test]
    public async Task Should_match_pinned_reversal_axis_swap_and_affine_parameter_maps()
    {
        var source = Sample();
        var native = await LoftCircleMatchingTests.ReadNative();
        var uReversed = source.Reverse(SurfaceParameterAxis.U);
        var vReversed = source.Reverse(SurfaceParameterAxis.V);
        var swapped = source.SwapUV();
        var mapped = source.Reparameterize(new(2, -3, 5, 1));
        await CheckSurface(uReversed, native["homogeneous-edit-reverse-u"]);
        await CheckSurface(vReversed, native["homogeneous-edit-reverse-v"]);
        await CheckSurface(swapped, native["homogeneous-edit-swap"]);
        await CheckSurface(mapped, native["homogeneous-edit-reparam"]);
        foreach (var u in new[] { 0d, .17, .51, .74, 1 })
            foreach (var v in new[] { 0d, .26, .58, .83, 1 })
            {
                var p = source.EvaluateHomogeneous(u, v);
                await Assert.That(Distance(p, uReversed.EvaluateHomogeneous(1 - u, v))).IsLessThan(1e-13);
                await Assert.That(Distance(p, vReversed.EvaluateHomogeneous(u, 1 - v))).IsLessThan(1e-13);
                await Assert.That(Distance(p, swapped.EvaluateHomogeneous(v, u))).IsLessThan(1e-13);
                await Assert.That(Distance(p, mapped.EvaluateHomogeneous(2 + 3 * u, -3 + 4 * v))).IsLessThan(1e-13);
            }
        await Assert.That(source.DomainU).IsEqualTo((0d, 1d));
        await Assert.That(source.DomainV).IsEqualTo((0d, 1d));
    }

    [Test]
    public async Task Should_keep_both_limits_of_full_multiplicity_including_a_projection_pole()
    {
        var controls = Enumerable.Range(0, 8).Select(i => new HomogeneousPoint3d(new(i + 1, i % 2, 0), 1 - i / 2)).ToArray();
        var source = new HomogeneousBSplineSurface(1, 1, controls, [0, 0, .5, .5, 1, 1], [0, 0, 1, 1]);
        var left = source.EvaluateHomogeneous(.5, .3, SplineKnotSide.Left, SplineKnotSide.Right);
        var right = source.EvaluateHomogeneous(.5, .3);
        await Assert.That(left.Weight).IsEqualTo(0);
        await Assert.That(left.Numerator.Length).IsGreaterThan(1);
        await Assert.That(right.Weight).IsEqualTo(-1);
        var (lower, upper) = source.Split(SurfaceParameterAxis.U, .5);
        var patches = source.DecomposeToBezierPatches();
        await Assert.That(Distance(left, lower.EvaluateHomogeneous(.5, .3))).IsLessThan(1e-14);
        await Assert.That(Distance(right, upper.EvaluateHomogeneous(.5, .3))).IsLessThan(1e-14);
        await Assert.That(Distance(left, patches[0, 0].EvaluateHomogeneous(.5, .3))).IsLessThan(1e-14);
        await Assert.That(Distance(right, patches[1, 0].EvaluateHomogeneous(.5, .3))).IsLessThan(1e-14);
        var higher = source.ElevateDegree(SurfaceParameterAxis.U, 3);
        await Assert.That(Distance(left, higher.EvaluateHomogeneous(.5, .3, SplineKnotSide.Left, SplineKnotSide.Right))).IsLessThan(1e-14);
        await Assert.That(Distance(right, higher.EvaluateHomogeneous(.5, .3))).IsLessThan(1e-14);
        var zeroLine = source.CreateIsoCurve(SurfaceParameterAxis.U, .5, SplineKnotSide.Left);
        await Assert.That(zeroLine.TryEvaluate(.3, out _)).IsFalse();

        var refined = source.InsertKnots(SurfaceParameterAxis.U, [.28, .28]);
        await Assert.That(refined.KnotsU.ToArray().Count(knot => knot == .28)).IsEqualTo(2);
        await Assert.That(Distance(source.EvaluateHomogeneous(.28, .3),
            refined.EvaluateHomogeneous(.28, .3, SplineKnotSide.Left, SplineKnotSide.Right))).IsLessThan(1e-14);
        await Assert.That(Distance(source.EvaluateHomogeneous(.28, .3), refined.EvaluateHomogeneous(.28, .3))).IsLessThan(1e-14);
    }

    [Test]
    public async Task Should_decompose_degree_zero_and_clamp_an_unclamped_selected_axis()
    {
        var controls = Enumerable.Range(0, 6).Select(i => new HomogeneousPoint3d(new(i, 2 - i, 1), i - 1)).ToArray();
        var panels = new HomogeneousBSplineSurface(0, 1, controls, [0, .4, .6, 1], [0, 0, 1, 1]).DecomposeToBezierPatches();
        await Assert.That(panels.GetLength(0)).IsEqualTo(3);
        for (var i = 0; i < 3; i++)
            await Assert.That(panels[i, 0].ControlPoints.SequenceEqual(controls.AsSpan(2 * i, 2))).IsTrue();

        var unclamped = new HomogeneousBSplineSurface(2, 1, controls, [0, 1, 2, 3, 4, 5], [0, 0, 1, 1]);
        var patch = unclamped.DecomposeToBezierPatches()[0, 0];
        await Assert.That(patch.KnotsU.SequenceEqual(new double[] { 2, 2, 2, 3, 3, 3 })).IsTrue();
        await CheckSameImage(unclamped, patch);
        await Assert.That(() => unclamped.InsertKnots(SurfaceParameterAxis.U, [2])).Throws<ArgumentException>();
        await Assert.That(() => unclamped.Split(SurfaceParameterAxis.V, 1)).Throws<ArgumentOutOfRangeException>();
    }

    private static HomogeneousBSplineSurface Sample()
    {
        var controls = new HomogeneousPoint3d[12];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 3; j++)
                controls[i * 3 + j] = new(new(i + 2 * j, 2 * i - j, (i + j) % 3), ((2 * i + j) % 5 - 2) / 2d);
        return new(2, 1, controls, [0, 0, 0, .4, 1, 1, 1], [0, 0, .55, 1, 1]);
    }

    private static async Task CheckSurface(HomogeneousBSplineSurface net, double[] native)
    {
        await Assert.That(net.DegreeU).IsEqualTo((int)native[0]);
        await Assert.That(net.DegreeV).IsEqualTo((int)native[1]);
        await Assert.That(net.KnotsU.Length).IsEqualTo((int)native[2]);
        await Assert.That(net.KnotsV.Length).IsEqualTo((int)native[3]);
        var offset = 4;
        for (var i = 0; i < net.KnotsU.Length; i++)
            await Assert.That(net.KnotsU[i]).IsEqualTo(native[offset++]).Within(1e-14);
        for (var i = 0; i < net.KnotsV.Length; i++)
            await Assert.That(net.KnotsV[i]).IsEqualTo(native[offset++]).Within(1e-14);
        await CheckControls(net.ControlPoints.ToArray(), native, offset);
    }

    private static async Task CheckControls(HomogeneousPoint3d[] controls, double[] native, int offset)
    {
        await Assert.That(native.Length - offset).IsEqualTo(controls.Length * 4);
        foreach (var actual in controls)
        {
            var expected = new HomogeneousPoint3d(new(native[offset], native[offset + 1], native[offset + 2]), native[offset + 3]);
            await Assert.That(Distance(actual, expected)).IsLessThan(1e-12);
            offset += 4;
        }
    }

    private static async Task CheckSameImage(HomogeneousBSplineSurface source, HomogeneousBSplineSurface edit)
    {
        var u = new ParameterInterval(edit.DomainU.Start, edit.DomainU.End);
        var v = new ParameterInterval(edit.DomainV.Start, edit.DomainV.End);
        foreach (var i in new[] { 0d, .13, .6, .91, 1 })
            foreach (var j in new[] { 0d, .24, .54, .83, 1 })
            {
                var a = u.Evaluate(i);
                var b = v.Evaluate(j);
                await Assert.That(Distance(source.EvaluateHomogeneous(a, b), edit.EvaluateHomogeneous(a, b))).IsLessThan(1e-12);
            }
    }

    private static double Distance(HomogeneousPoint3d a, HomogeneousPoint3d b) =>
        double.Hypot(a.Numerator.Subtract(b.Numerator).Length, a.Weight - b.Weight);
}
