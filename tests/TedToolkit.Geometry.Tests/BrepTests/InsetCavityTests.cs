using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class InsetCavityTests
{
    [Test]
    public async Task Should_accept_only_regions_with_a_behind_witness_and_no_ahead_witness()
    {
        var source = Box();
        var inner = source.OffsetSolid(-1);
        var straddling = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(7, 2, 1.5)), 2, 2, 1);
        var shifted = source.Transform(Transform3d.FromFrame(Frame3d.Identity.Translate(new(1, 0, 0))));
        var candidates = BrepStitcher.Compose([inner, straddling, shifted, source]);

        var kept = source.CheckInsetCavity(candidates, new(1), 1);
        await Assert.That(kept).IsEqualTo(new BrepInsetCavity(6, 0));
        await Assert.That(kept.IsCavity).IsTrue();
        await Assert.That(source.CheckInsetCavity(candidates, new(2), 1)).IsEqualTo(new BrepInsetCavity(0, 2));
        await Assert.That(source.CheckInsetCavity(candidates, new(3), 1)).IsEqualTo(new BrepInsetCavity(1, 1));
        await Assert.That(source.CheckInsetCavity(candidates, new(4), 1)).IsEqualTo(new BrepInsetCavity(0, 0));
    }

    [Test]
    public async Task Should_select_every_qualifying_cavity_and_omit_the_other_finite_regions()
    {
        var first = Box();
        var second = first.Transform(Transform3d.FromFrame(Frame3d.Identity.Translate(new(50, 0, 0))));
        var source = BrepStitcher.Compose([first, second]);
        var spurious = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(20, 0, 0)), 3, 3, 3);
        var inset = BrepStitcher.Compose([first.OffsetSolid(-1), spurious, second.OffsetSolid(-1)]);
        var portable = BrepConverter.ToRecordWithRadialUses(inset);
        portable.ValidateTopology(requireMatchingTrimParameters: true);

        var selected = BrepOperations.GetInsetRegionsToKeep(BrepConverter.ToRecordWithRadialUses(source), portable, 1);
        await Assert.That(selected.Select(id => id.Index).ToArray()).IsEquivalentTo([1, 3]);
        await Assert.That(selected[0]).IsEqualTo(new BrepRegionId(1));

        var cavity = BrepOperations.BuildInsetCavity(BrepConverter.ToRecord(source), portable, 1);
        cavity.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(cavity);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(96).Within(1e-7);
    }

    [Test]
    public async Task Should_keep_the_default_finite_regions_when_the_witnesses_give_no_selection()
    {
        var source = Box();
        var other = source.Transform(Transform3d.FromFrame(Frame3d.Identity.Translate(new(50, 0, 0))));
        var inset = BrepStitcher.Compose([source, other]);

        await Assert.That(source.CheckInsetCavity(inset, new(1), 1).IsCavity).IsFalse();
        await Assert.That(source.CheckInsetCavity(inset, new(2), 1).IsCavity).IsFalse();
        await Assert.That(source.GetInsetRegionsToKeep(inset, 1).Select(id => id.Index).ToArray()).IsEquivalentTo([1, 2]);
        await Assert.That(source.GetInsetRegionsToKeep(other, 1).Single()).IsEqualTo(new BrepRegionId(1));
        await Assert.That(() => source.GetInsetRegionsToKeep(other, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.GetInsetRegionsToKeep(other, 1, new CancellationToken(true))).Throws<OperationCanceledException>();
        var empty = new Brep([], [], [], [], [], [new(true, [])]);
        await Assert.That(source.GetInsetRegionsToKeep(empty, 1).Length).IsEqualTo(0);
        await Assert.That(() => source.BuildInsetCavity(empty, 1)).Throws<InvalidOperationException>();
    }

    [Test]
    public async Task Should_remove_an_internal_face_between_two_retained_inset_regions()
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, 4);
        var second = first.Transform(Transform3d.FromFrame(Frame3d.Identity.Translate(new(4, 0, 0))));
        var (inset, _) = Brep.MergePiecewise(first, second);
        var source = Box().Transform(Transform3d.FromFrame(Frame3d.Identity.Translate(new(50, 0, 0))));

        await Assert.That(inset.Regions.Length).IsEqualTo(3);
        await Assert.That(inset.Faces.Length).IsEqualTo(11);
        var cavity = source.BuildInsetCavity(inset, 1);
        await Assert.That(cavity.IsManifoldSolid).IsTrue();
        await Assert.That(cavity.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(cavity.Faces.Length).IsEqualTo(10);
        await Assert.That(cavity.GetVolume(1e-8)).IsEqualTo(128).Within(1e-7);
        BrepConverter.ToRecordWithRadialUses(cavity).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_identify_the_void_of_the_recorded_closed_planar_wall()
    {
        var source = Box();
        var native = await SolidCoreReference.ReadObservations("planar_solid_shell", "TEDTOOLKIT_PLANAR_SOLID_SHELL_REFERENCE");
        var wall = source.Shell(-1);
        var region = Array.FindIndex(wall.Regions.ToArray(), candidate => !candidate.IsExterior && candidate.IsVoid);

        await Assert.That(region).IsGreaterThan(0);
        await Assert.That(wall.GetVolume(1e-8)).IsEqualTo(native["inward-closed"][5]).Within(1e-7);
        var proof = BrepOperations.CheckInsetCavity(BrepConverter.ToRecord(source), BrepConverter.ToRecord(wall), new(region), 1);
        await Assert.That(proof).IsEqualTo(new BrepInsetCavity(6, 0));
    }

    [Test]
    public async Task Should_refuse_exterior_regions_and_invalid_wall_distances()
    {
        var source = Box();
        await Assert.That(() => source.CheckInsetCavity(source, new(0), 1)).Throws<ArgumentException>();
        await Assert.That(() => source.CheckInsetCavity(source, new(1), 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.CheckInsetCavity(source, new(1), 1, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 8, 6, 4);
}
