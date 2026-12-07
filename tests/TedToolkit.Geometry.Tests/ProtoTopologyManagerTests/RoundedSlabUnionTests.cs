using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundedSlabUnionTests
{
    /// <summary>Retains one tangent rail through the near slab and preserves the separate rails when the slab clears the round.</summary>
    [Test]
    [Arguments("near", 1e-5, false)]
    [Arguments("near-swapped", 1e-5, true)]
    [Arguments("middle", 2e-5, false)]
    [Arguments("middle-swapped", 2e-5, true)]
    [Arguments("upper", 2.5e-5, false)]
    [Arguments("upper-swapped", 2.5e-5, true)]
    [Arguments("away", 1e-4, false)]
    [Arguments("away-swapped", 1e-4, true)]
    public async Task Should_join_the_slab_across_the_rounded_box_tangent_line(string key, double offset, bool swapped)
    {
        const double tolerance = 1e-5;
        const double numerical = 1e-9;
        var block = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var corner = Enumerable.Range(0, block.Edges.Length).Select(i => new BrepEdgeId(i)).Single(TouchesAxis);
        await Assert.That(ExactRoundBuilder.TryRoundEdges(block, [corner], 2, out var round)).IsTrue();
        var slab = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2 + offset, -5, 0)), 6, 10, 5);
        var (first, second) = swapped ? (slab, round!) : (round!, slab);
        var native = await SolidCoreReference.ReadObservations("rounded_slab_union", "TEDTOOLKIT_ROUNDED_SLAB_UNION_REFERENCE");
        var expected = native[key];

        var result = Brep.Boolean(first, second, BrepBooleanOperation.Union, tolerance);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsEqualTo(expected[4] == 1);
        await Assert.That((result.Faces.Length, result.Vertices.Length, result.Edges.Length))
            .IsEqualTo(((int)expected[0], (int)expected[1], (int)expected[2]));
        await Assert.That(result.GetVolume()).IsEqualTo(expected[3]).Within(1e-8);
        BrepConverter.ToRecordWithRadialUses(result).ValidateTopology(requireMatchingTrimParameters: true);

        var stations = result.Vertices.ToArray().Select(vertex => vertex.Point)
            .Where(point => Math.Abs(point.X - 2) < 1e-3 && Math.Abs(point.Y) < 1e-3)
            .OrderBy(point => Math.Round(point.Z, 10)).ThenBy(point => point.X).ToArray();
        var separate = offset >= 1e-4;
        await Assert.That(stations.Length * 3).IsEqualTo(expected.Length - 5);
        for (var i = 0; i < stations.Length; i++)
        {
            // Near contacts can choose different representatives inside the same authored reach.
            var xTolerance = separate || i == stations.Length - 1 ? numerical : offset + numerical;
            await Assert.That(stations[i].X).IsEqualTo(expected[5 + 3 * i]).Within(xTolerance);
            await Assert.That(stations[i].Y).IsEqualTo(expected[6 + 3 * i]).Within(numerical);
            await Assert.That(stations[i].Z).IsEqualTo(expected[7 + 3 * i]).Within(numerical);
        }

        var roundFace = Enumerable.Range(0, result.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => result.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var rails = result.GetFaceEdgeIds(roundFace).Select(id => ReadRail(result, id, roundFace, offset + numerical))
            .Where(rail => rail.HasValue).Select(rail => rail.GetValueOrDefault()).OrderBy(rail => rail.Bottom).ToArray();
        await Assert.That(rails.Length).IsEqualTo(separate ? 1 : 2);
        if (!separate)
        {
            await Assert.That(rails[0].Bottom).IsEqualTo(0d).Within(numerical);
            await Assert.That(rails[0].Top).IsEqualTo(5d).Within(numerical);
            await Assert.That(Math.Abs(rails[0].NeighborNormal.X)).IsEqualTo(1d).Within(numerical);
        }
        await Assert.That(rails[^1].Bottom).IsEqualTo(separate ? 0d : 5d).Within(numerical);
        await Assert.That(rails[^1].Top).IsEqualTo(10d).Within(numerical);
        await Assert.That(Math.Abs(rails[^1].NeighborNormal.Y)).IsEqualTo(1d).Within(numerical);

        bool TouchesAxis(BrepEdgeId id)
        {
            var entity = block.GetEdge(id);
            var a = block.GetVertex(entity.StartVertex!.Value).Point;
            var b = block.GetVertex(entity.EndVertex!.Value).Point;
            return Math.Abs(a.X) + Math.Abs(a.Y) + Math.Abs(b.X) + Math.Abs(b.Y) < numerical;
        }
    }

    private static (double Bottom, double Top, Vector3d NeighborNormal)? ReadRail(Brep body, BrepEdgeId id,
        BrepFaceId round, double reach)
    {
        var edge = body.GetEdge(id);
        var first = edge.Curve.Evaluate(edge.Interval.Min);
        var last = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        if (Math.Abs(first.X - 2) > reach || Math.Abs(last.X - 2) > reach ||
            Math.Abs(first.Y) > 1e-9 || Math.Abs(last.Y) > 1e-9 || Math.Abs(first.Z - last.Z) <= 1e-9)
            return null;
        var radial = body.GetRadialEdgeUses(id);
        if (radial is not [var a, var b] || a.Face != round && b.Face != round)
            return null;
        var neighbor = body.GetFace(a.Face == round ? b.Face : a.Face);
        var plane = neighbor.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(neighbor.Surface, relativeTolerance: 0);
        return plane is not null && plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal)
            ? (Math.Min(first.Z, last.Z), Math.Max(first.Z, last.Z), normal) : null;
    }
}
