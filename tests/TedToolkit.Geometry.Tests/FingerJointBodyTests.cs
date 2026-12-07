using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FingerJointBodyTests
{
    [Test]
    public async Task Should_make_closed_tools_for_each_plate_and_use_their_original_frames()
    {
        var first = FirstPlate(100);
        var second = SecondPlate().Translate(new(30, 0, 0));
        var sideways = new Transform3d(new(17, -21, 8), new(0, 1, 0), new(-1, 0, 0), new(0, 0, 1));
        var secondPlacement = Transform3d.Identity.Translate(new(-30, 0, 0)).Then(sideways);
        var firstRecord = BrepConverter.ToRecord(first);
        var secondRecord = BrepConverter.ToRecord(second);
        var cutters = BrepOperations.CreateFingerJointCutters(firstRecord, secondRecord, new(2), sideways,
            secondPlacement, sideways);
        await Assert.That(cutters is { First: not null, Second: not null }).IsTrue();
        var byFirst = BrepConverter.ToKernel(cutters!.First!);
        var bySecond = BrepConverter.ToKernel(cutters.Second!);
        await Assert.That(byFirst.GetMaterialCensus().SolidCount).IsEqualTo(2);
        await Assert.That(bySecond.GetMaterialCensus().SolidCount).IsEqualTo(3);
        await Assert.That(byFirst.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(bySecond.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(byFirst.GetBounds(BrepBoundsMode.Tight, 0).Min.X).IsEqualTo(20).Within(1e-6);
        await Assert.That(bySecond.GetBounds(BrepBoundsMode.Tight, 0).Min.X).IsEqualTo(30).Within(1e-6);
        await Assert.That(byFirst.GetVolume()).IsEqualTo(2 * 20 * 6.000002 * 6).Within(1e-5);
        await Assert.That(bySecond.GetVolume()).IsEqualTo(3 * 20 * 6.000002 * 6).Within(1e-5);

        await Assert.That(BrepOperations.FingerJointPlatesIntersect(firstRecord, secondRecord,
            sideways, secondPlacement, sideways)).IsTrue();
        var cutFirst = Brep.Boolean(first, byFirst, BrepBooleanOperation.Difference, tolerance: 1e-7);
        var cutSecond = Brep.Boolean(second, bySecond, BrepBooleanOperation.Difference, tolerance: 1e-7);
        await Assert.That(cutFirst.IsManifoldSolid && cutSecond.IsManifoldSolid).IsTrue();
        await Assert.That(BrepOperations.FingerJointPlatesIntersect(BrepConverter.ToRecord(cutFirst), BrepConverter.ToRecord(cutSecond),
            sideways, secondPlacement, sideways)).IsFalse();
    }

    [Test]
    public async Task Should_plan_each_disconnected_overlap_and_swap_the_assignment_when_inverted()
    {
        var first = BrepRecord.CreateMaterialCompound([
            BrepConverter.ToRecord(FirstPlate(40)),
            BrepConverter.ToRecord(FirstPlate(40).Translate(new(60, 0, 0))),
        ]).Record;
        var second = BrepConverter.ToRecord(SecondPlate());
        var cutters = BrepOperations.CreateFingerJointCutters(first, second, new(1, Invert: true));
        await Assert.That(cutters is { First: not null, Second: not null }).IsTrue();
        await Assert.That(BrepConverter.ToKernel(cutters!.First!).GetMaterialCensus().SolidCount).IsEqualTo(4);
        await Assert.That(BrepConverter.ToKernel(cutters.Second!).GetMaterialCensus().SolidCount).IsEqualTo(2);
    }

    [Test]
    public async Task Should_return_no_cutters_for_parallel_or_disjoint_plates()
    {
        var first = BrepConverter.ToRecord(FirstPlate(100));
        var second = BrepConverter.ToRecord(SecondPlate());
        await Assert.That(BrepOperations.CreateFingerJointCutters(first, first, new(1))).IsNull();
        var away = Transform3d.Identity.Translate(new(150, 0, 0));
        await Assert.That(BrepOperations.CreateFingerJointCutters(first, second, new(1), secondToWorld: away)).IsNull();
        await Assert.That(BrepOperations.FingerJointPlatesIntersect(first, second, secondToWorld: away)).IsFalse();
    }

    [Test]
    public async Task Should_clip_zero_clearance_cutters_to_a_stepped_overlap()
    {
        var wide = FirstPlate(50);
        var narrow = BrepPrimitives.CreateBox(default, 50, 20, 6).Translate(new(50, 0, -3));
        var stepped = Brep.Boolean(wide, narrow, BrepBooleanOperation.Union);
        var cutters = BrepOperations.CreateFingerJointCutters(BrepConverter.ToRecord(stepped),
            BrepConverter.ToRecord(SecondPlate()), new(2));

        await Assert.That(cutters is { First: not null, Second: not null }).IsTrue();
        var first = BrepConverter.ToKernel(cutters!.First!);
        var second = BrepConverter.ToKernel(cutters.Second!);
        await Assert.That(first.GetVolume()).IsEqualTo(1_080).Within(1e-5);
        await Assert.That(second.GetVolume()).IsEqualTo(1_620).Within(1e-5);
        await Assert.That(first.GetMaterialCensus().SolidCount).IsEqualTo(2);
        await Assert.That(second.GetMaterialCensus().SolidCount).IsEqualTo(3);
    }

    private static Brep FirstPlate(double length) => BrepPrimitives.CreateBox(default, length, 40, 6).Translate(new(0, -20, -3));

    private static Brep SecondPlate() => BrepPrimitives.CreateBox(default, 100, 6, 40).Translate(new(0, -3, -20));
}
