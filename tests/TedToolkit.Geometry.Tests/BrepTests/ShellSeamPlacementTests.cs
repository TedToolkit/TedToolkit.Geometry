using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ShellSeamPlacementTests
{
    [Test]
    public async Task Should_find_the_widest_angular_windows_including_a_window_across_the_seam()
    {
        var reason = Brep.ReadShellCover([.1, Math.Tau - .2], out var cover);
        var gap = Brep.WidestShellMeridianGap([new(Math.Tau - .5, Math.Tau + .5), new(2, 2.5)]);
        var full = Brep.WidestShellMeridianGap([new(0, Math.PI), new(Math.PI, Math.Tau)]);

        await Assert.That(reason).IsNull();
        await Assert.That(cover.Min).IsEqualTo(Math.Tau - .2).Within(1e-12);
        await Assert.That(cover.Length).IsEqualTo(.3).Within(1e-12);
        await Assert.That(gap.GetValueOrDefault().Min).IsEqualTo(2.5).Within(1e-12);
        await Assert.That(gap.GetValueOrDefault().Length).IsEqualTo(Math.Tau - 3).Within(1e-12);
        await Assert.That(full).IsNull();
        await Assert.That(Brep.ReadShellCover([0, Math.PI], out _)).IsEqualTo(ShellSeamPlacementStatus.FeatureSpansHalfTurn);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_select_and_move_to_the_middle_of_the_clear_region_on_a_cylinder(bool twoPockets)
    {
        var (drum, wall) = TryMoveCylindricalBandSeamTests.CreateCylinderWithSectorFeature(twoPockets);
        var choice = drum.GetShellSeamPlacement(wall);
        var direction = choice.Direction.GetValueOrDefault();
        var component = Math.Sqrt(.5);

        await Assert.That(choice.Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
        await Assert.That(choice.FreeAngularWindow.GetValueOrDefault().Length).IsEqualTo(1.5 * Math.PI).Within(1e-9);
        await Assert.That(direction.Subtract(new(component, -component, 0)).Length).IsLessThan(1e-9);
        await Assert.That(drum.TryMoveCylindricalBandSeam(wall, direction, out var moved)).IsTrue();
        await Assert.That(moved.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(moved.GetVolume(1e-8)).IsEqualTo(drum.GetVolume(1e-8)).Within(1e-7);
        await Assert.That(moved.GetShellSeamPlacement(wall).Status).IsEqualTo(ShellSeamPlacementStatus.AlreadyClear);
    }

    [Test]
    public async Task Should_measure_a_conical_bands_inner_loop_and_leave_a_plain_band_or_cap_unchanged()
    {
        var cone = BrepPrimitives.CreateCone(Frame3d.Identity, 5, 3, 10);
        var ids = Enumerable.Range(0, cone.Faces.Length).Select(index => new BrepFaceId(index)).ToArray();
        var wall = ids.Single(id => cone.GetFace(id).SurfaceLabel is ConeFaceLabel);
        var cap = ids.First(id => id != wall);
        await Assert.That(cone.GetShellSeamPlacement(wall).Status).IsEqualTo(ShellSeamPlacementStatus.NoFeature);
        await Assert.That(cone.GetShellSeamPlacement(cap).Status).IsEqualTo(ShellSeamPlacementStatus.NotClosedBand);

        var chart = cone.GetFace(wall).Surface;
        var domain = chart.ActiveSurfaceBounds;
        var u = new ParameterInterval(domain.U.Evaluate(.25), domain.U.Evaluate(.5));
        var v = new ParameterInterval(domain.V.Evaluate(.25), domain.V.Evaluate(.5));
        BSplineCurve[] border = [chart.CreateIsoCurveAtV(v.Min).Extract(u), chart.CreateIsoCurveAtU(u.Max).Extract(v),
            chart.CreateIsoCurveAtV(v.Max).Extract(u), chart.CreateIsoCurveAtU(u.Min).Extract(v)];
        var split = cone.SplitFaceByCurves(wall, border) ?? throw new InvalidOperationException("The conical band could not be divided.");
        var outside = split.Regions.Single(region => split.Body.GetFace(region.Face).Loops.Length == 2).Face;
        var placement = split.Body.GetShellSeamPlacement(outside);

        await Assert.That(placement.Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
        await Assert.That(placement.FreeAngularWindow.GetValueOrDefault().Length).IsEqualTo(1.5 * Math.PI).Within(1e-9);

        var prepared = split.Body.PrepareAnalyticBandShellSeams([], includeRimFeatures: false, CancellationToken.None);
        await Assert.That(prepared.Turns.Length).IsEqualTo(1);
        await Assert.That(prepared.Turns[0].Source).IsEqualTo(outside);
        await Assert.That(prepared.Body.GetShellSeamPlacement(outside).Status).IsEqualTo(ShellSeamPlacementStatus.AlreadyClear);
        var restored = prepared.Body.RestoreAnalyticBandShellSeams(prepared.Turns, CancellationToken.None);
        await Assert.That(restored.FailedFaces.Length).IsEqualTo(0);
        await Assert.That(restored.Body.GetShellSeamPlacement(outside).Status).IsEqualTo(ShellSeamPlacementStatus.Turn);
        await Assert.That(restored.Body.GetVolume(1e-8)).IsEqualTo(cone.GetVolume(1e-8)).Within(1e-7);
    }

    [Test]
    public async Task Should_restore_a_prepared_cylinder_after_exchange_and_respect_opening_faces()
    {
        var (source, wall) = TryMoveCylindricalBandSeamTests.CreateCylinderWithSectorFeature();
        var open = source.PrepareAnalyticBandShellSeams([wall], includeRimFeatures: false, CancellationToken.None);
        var prepared = source.PrepareAnalyticBandShellSeams([], includeRimFeatures: false, CancellationToken.None);

        await Assert.That(source.TryReadCylindricalBandSeamDirection(wall, out var originalSeam)).IsTrue();
        await Assert.That(open.Turns.Length).IsEqualTo(0);
        await Assert.That(ReferenceEquals(open.Body, source)).IsTrue();
        await Assert.That(prepared.Turns.Length).IsEqualTo(1);
        await Assert.That(prepared.FailedFaces.Length).IsEqualTo(0);
        await Assert.That(prepared.Body.GetShellSeamPlacement(wall).Status).IsEqualTo(ShellSeamPlacementStatus.AlreadyClear);

        var record = BrepConverter.ToRecordWithRadialUses(prepared.Body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var exchanged = BrepConverter.ToKernel(record, validateTopology: true);
        var restored = exchanged.RestoreAnalyticBandShellSeams(prepared.Turns, CancellationToken.None);
        await Assert.That(restored.FailedFaces.Length).IsEqualTo(0);
        await Assert.That(restored.Body.TryReadCylindricalBandSeamDirection(wall, out var restoredSeam)).IsTrue();
        await Assert.That(restoredSeam.Subtract(originalSeam).Length).IsLessThan(1e-9);
        await Assert.That(restored.Body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(restored.Body.GetVolume(1e-8)).IsEqualTo(source.GetVolume(1e-8)).Within(1e-7);
    }

    [Test]
    public async Task Should_rebuild_both_frustum_rims_and_restore_the_original_meridian()
    {
        var original = BrepPrimitives.CreateCone(Frame3d.Identity, 5, 3, 10);
        var wall = Enumerable.Range(0, original.Faces.Length).Select(index => new BrepFaceId(index))
            .Single(id => original.GetFace(id).SurfaceLabel is ConeFaceLabel);
        var component = Math.Sqrt(.5);
        var ruling = new Vector3d(-component, component, 0);
        var turned = original.TryMoveConicalBandSeam(wall, ruling, out var moved);

        await Assert.That(turned).IsTrue();
        var movedLabel = (ConeFaceLabel)moved.GetFace(wall).SurfaceLabel!;
        await Assert.That(movedLabel.Frame.XAxis.Subtract(ruling).Length).IsLessThan(1e-9);
        await Assert.That(moved.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(moved.GetVolume(1e-8)).IsEqualTo(original.GetVolume(1e-8)).Within(1e-7);
        await Assert.That(moved.TryMoveConicalBandSeam(wall, Frame3d.Identity.XAxis, out var restored)).IsTrue();
        var restoredLabel = (ConeFaceLabel)restored.GetFace(wall).SurfaceLabel!;
        await Assert.That(restoredLabel.Frame.XAxis.Subtract(Frame3d.Identity.XAxis).Length).IsLessThan(1e-9);
        await Assert.That(restored.CheckTopology().Length).IsEqualTo(0);
    }
}
