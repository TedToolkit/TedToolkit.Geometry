using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableTSplineParityTests
{
    [Test]
    public async Task Should_keep_the_junction_through_a_portable_edit_and_only_refine_when_requested()
    {
        var flat = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var baseRecord = (TSplineSurfaceRecord)SurfaceConverter.ToRecord(flat);
        var split = SurfaceOperations.SplitTSplineCells(baseRecord, [new(1.5, 1.5)]);
        var moved = SurfaceOperations.MoveTSplineControls(split, [new(23, new(0, 0, 10))]);
        var json = JsonSerializer.Serialize<SurfaceRecord>(moved);
        var copy = JsonSerializer.Deserialize<SurfaceRecord>(json) as TSplineSurfaceRecord ??
            throw new InvalidOperationException("Missing T-mesh data.");
        await Assert.That(copy.Controls.Length).IsEqualTo(54);
        await Assert.That(copy.Runs.SequenceEqual(moved.Runs)).IsTrue();
        await Assert.That(copy.Weights.SequenceEqual(moved.Weights)).IsTrue();
        await Assert.That(baseRecord.Controls.Length).IsEqualTo(49);
        var chart = (TSplineSurface3d)SurfaceConverter.ToKernel(copy);
        await Assert.That(chart.IsRegular).IsFalse();
        await Assert.That(chart.Evaluate(1.5, 1.5).Z).IsEqualTo(3240d / 577).Within(1e-12);

        var patch = (BSplineSurface)SurfaceConverter.ToKernel(SurfaceOperations.ToSplineSurface(copy));
        await Assert.That(patch.Evaluate(1.25, 1.25).OffsetFrom(chart.Evaluate(1.25, 1.25)).Length).IsLessThan(1e-10);
        var replay = SurfaceOperations.CreateTSpline((SplineSurfaceRecord)SurfaceConverter.ToRecord(flat.ToTensor()));
        await Assert.That(replay.Controls.SequenceEqual(baseRecord.Controls)).IsTrue();
        var joined = SurfaceOperations.MergeTSplineCells(copy,
            [new(1.25, 1.25), new(1.75, 1.25), new(1.25, 1.75), new(1.75, 1.75)]);
        await Assert.That(joined.Controls.SequenceEqual(baseRecord.Controls)).IsTrue();
        await Assert.That(joined.Runs.SequenceEqual(baseRecord.Runs)).IsTrue();
    }

    [Test]
    public async Task Should_reject_missing_or_invalid_topology_before_evaluation()
    {
        var cage = (TSplineSurfaceRecord)SurfaceConverter.ToRecord(TSplineSurface3d.CreateFlat(5, 2, 2, 2, 1));
        var runs = cage.Runs.SetItem(0, new(true, 0, 0, cage.KnotsV.Length));
        await Assert.That(() => SurfaceConverter.ToKernel(cage with { Runs = runs })).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ToKernel(cage with { Weights = [] })).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ToKernel(cage with { Runs = cage.Runs.RemoveAt(0) })).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ToKernel(cage with { DegreeU = 2 })).Throws<ArgumentException>();
    }
}
