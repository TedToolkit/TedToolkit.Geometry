// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore-ops/src/split/tests.rs::a_spline_sheet_is_cut_by_strips_inside_it.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SplitFacesInteriorStripTests
{
    /// <summary>Partitions the pinned cubic sheet into its four-strip inner face and the holed original face.</summary>
    [Test]
    public async Task Should_form_a_closed_face_from_four_interior_strips()
    {
        var source = MakeSheet();
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        var before = JsonSerializer.Serialize(stock);
        var original = source.GetFace(new(0)).NurbsForm;
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((1, 4, 4));
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var outcome = BrepOperations.SplitFaces(stock, [new(0)], MakeStrips());
        await Assert.That(outcome.HasValue).IsTrue();
        var changed = outcome!.Value;
        await Assert.That(changed.AdditionalFaces.ToArray()).IsEquivalentTo(new[] { 1 });
        changed.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(changed.Body, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsOrientedSheet).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((2, 8, 8));
        await Assert.That(body.GetFace(new(0)).Loops.Length).IsEqualTo(2);
        await Assert.That(body.GetFace(new(1)).Loops.Length).IsEqualTo(1);
        await Assert.That(body.GetLoop(body.GetFace(new(0)).Loops[1]).TrimCount).IsEqualTo(4);
        await Assert.That(body.GetLoop(body.GetFace(new(1)).Loops[0]).TrimCount).IsEqualTo(4);
        for (var i = 0; i < 2; i++)
        {
            var chart = body.GetFace(new(i)).NurbsForm;
            await Assert.That((chart.DegreeU, chart.DegreeV)).IsEqualTo((original.DegreeU, original.DegreeV));
            await Assert.That(chart.ControlPoints.SequenceEqual(original.ControlPoints) &&
                chart.KnotsU.SequenceEqual(original.KnotsU) && chart.KnotsV.SequenceEqual(original.KnotsV)).IsTrue();
        }
        for (var i = 0; i < 4; i++)
            await Assert.That(JsonSerializer.Serialize(changed.Body.Edges[i] with { Uses = null }))
                .IsEqualTo(JsonSerializer.Serialize(stock.Edges[i] with { Uses = null }));
        for (var i = 4; i < 8; i++)
        {
            var uses = body.GetRadialEdgeUses(new(i)).ToArray();
            await Assert.That(uses.Length == 2 && uses[0].Face != uses[1].Face && uses[0].IsUpper != uses[1].IsUpper).IsTrue();
        }

        await Assert.That(body.ClassifyFaceUv(new(0), new(.5, 20)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(body.ClassifyFaceUv(new(1), new(.5, 20)).Location).IsEqualTo(BrepFacePointLocation.Interior);
        // The strip section area is the original cubic arc length between x=12 and x=28, times 16.
        await Assert.That(body.GetFaceArea(new(1), 1e-10)).IsEqualTo(264.10031785360326).Within(1e-6);
        var area = source.GetSurfaceArea(1e-10);
        await Assert.That(body.GetSurfaceArea(1e-10)).IsEqualTo(area).Within(area * 1e-9);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    /// <summary>Leaves the original sheet intact when one strip stops short and the four curves do not form a loop.</summary>
    [Test]
    public async Task Should_leave_a_four_strip_chain_open()
    {
        var stock = BrepConverter.ToRecordWithRadialUses(MakeSheet());
        var before = JsonSerializer.Serialize(stock);
        var outcome = BrepOperations.SplitFaces(stock, [new(0)], MakeStrips(lastLength: 15));
        await Assert.That(outcome.HasValue).IsFalse();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    private static Brep MakeSheet()
    {
        var spline = new BSplineSurface(3, 1,
            [new(0, 0, 0), new(0, 40, 0), new(13, 0, -8), new(13, 40, -8),
             new(27, 0, 8), new(27, 40, 8), new(40, 0, 0), new(40, 40, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 40, 40]);
        return BrepPrimitives.CreateSurfaceSheet(spline, new Bounds2d(0, 0, 1, 40), tolerance: 1e-6);
    }

    private static (SurfaceRecord Surface, Bounds2d Domain)[] MakeStrips(double lastLength = 16) =>
        [Strip(new(12, 12, 0), new(1, 0, 0), 16), Strip(new(28, 12, 0), new(0, 1, 0), 16),
         Strip(new(28, 28, 0), new(-1, 0, 0), 16), Strip(new(12, 28, 0), new(0, -1, 0), lastLength)];

    private static (SurfaceRecord Surface, Bounds2d Domain) Strip(Coordinate3 origin, Coordinate3 direction, double length) =>
        (new PlaneSurfaceRecord(origin, new(0, 0, 1), direction), new(-60, 0, 60, length));
}
