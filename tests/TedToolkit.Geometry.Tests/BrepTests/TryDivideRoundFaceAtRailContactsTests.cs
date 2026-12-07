using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryDivideRoundFaceAtRailContactsTests
{
    private const double Tolerance = 1e-6;
    private const double Radius = .35;

    [Test]
    [Arguments("divide-low", 1.2, false)]
    [Arguments("divide-high", 3.7, true)]
    public async Task Should_divide_the_round_without_changing_the_solid(string key, double height, bool reversed)
    {
        var native = (await SolidCoreReference.ReadObservations("segmented_rollover_edits",
            "TEDTOOLKIT_SEGMENTED_ROLLOVER_EDITS_REFERENCE"))[key];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 5);
        var id = Enumerable.Range(0, box.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = box.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(new(0, 0, 2.5)).Length < Tolerance;
        });
        var source = box.GetEdge(id);
        var sides = box.GetRadialEdgeUses(id).ToArray();
        if (reversed)
            Array.Reverse(sides);
        var fraction = source.Curve.Evaluate(source.Interval.Min).Z == 0 ? height / 5 : 1 - height / 5;
        var offsets = new BrepBlendEdgeOffsets(id, sides[0].Face, ReadRadius(sides[0].Face),
            sides[1].Face, ReadRadius(sides[1].Face));
        await Assert.That(box.TryCreateBlendEdgeSection(offsets, source.Interval.Evaluate(fraction),
            BrepBlendSectionKind.CircularRound, out var section)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(box, id, Radius, out var rounded, out var roundFace)).IsTrue();
        var original = rounded!;
        var contacts = section!.Contacts;

        var found = original.TryDivideRoundFaceAtRailContacts(roundFace, contacts, out var division);

        await Assert.That(found).IsTrue();
        var result = division!.Body;
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[2]);
        var areas = new[] { result.GetFaceArea(roundFace, 1e-9), result.GetFaceArea(division.NewFace, 1e-9) };
        Array.Sort(areas);
        await Assert.That(areas[0]).IsEqualTo(native[3]).Within(5 * Tolerance);
        await Assert.That(areas[1]).IsEqualTo(native[4]).Within(5 * Tolerance);
        await Assert.That(result.GetSurfaceArea(1e-9)).IsEqualTo(native[5]).Within(5 * Tolerance);
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(native[6]).Within(5 * Tolerance);
        await Assert.That(result.GetRadialEdgeUses(division.Section).Length).IsEqualTo((int)native[7]);
        await Assert.That(result.IsManifoldSolid).IsEqualTo(native[8] == 1);
        await Assert.That(result.CheckTopology()).IsEmpty();
        var edge = result.GetEdge(division.Section);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(contacts.First.Point).Length).IsLessThan(Tolerance);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(contacts.Second.Point).Length).IsLessThan(Tolerance);
        for (var i = 0; i <= 8; i++)
        {
            var sample = edge.Curve.Evaluate(edge.Interval.Evaluate(i / 8d));
            await Assert.That(sample.Z).IsEqualTo(height).Within(Tolerance);
            await Assert.That(sample.OffsetFrom(contacts.OffsetCenter).Length).IsEqualTo(Radius).Within(Tolerance);
        }
        await Assert.That(result.TryDivideRoundFaceAtRailContacts(roundFace, contacts, out var duplicate)).IsFalse();
        await Assert.That(duplicate).IsNull();
        var (record, _) = BrepConverter.ToRecordWithOrder(result, splitTouchingSolids: false);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);

        double ReadRadius(BrepFaceId face)
        {
            var surface = box.GetFace(face).Surface;
            var midpoint = surface.ActiveSurfaceBounds.Midpoint;
            var (_, du, dv) = surface.EvaluateWithDerivatives(midpoint.X, midpoint.Y);
            return Math.CopySign(Radius, du.Cross(dv).Dot(new(1, 1, 0)));
        }
    }
}
