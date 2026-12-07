using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryRetraceTangentBlendRolloverTests
{
    [Test]
    [Arguments("forward")]
    [Arguments("backward")]
    [Arguments("opposed-normal")]
    public async Task Should_detect_the_tangent_transition_from_only_the_guide_and_radius(string key)
    {
        var (source, guide, _, _, _, _) = Prepare(key);
        var sectors = (await SolidCoreReference.ReadObservations("tangent_rollover_retrace",
            "TEDTOOLKIT_TANGENT_ROLLOVER_RETRACE_REFERENCE"))[key];
        var trimsInstead = sectors[0] == 1 && sectors[^2] == sectors[^1];

        var built = ExactRoundBuilder.TryInsertOpenRound(source, guide, Radius, out var result, out var firstRoundFace);

        await Assert.That(built).IsEqualTo(!trimsInstead).Because(key);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(6).Within(Tolerance);
        if (!built)
        {
            await Assert.That(result).IsNull();
            return;
        }

        var native = (await SolidCoreReference.ReadObservations("tangent_rollover_insertion",
            "TEDTOOLKIT_TANGENT_ROLLOVER_INSERTION_REFERENCE"))[key];
        var body = result!;
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[5] == 1);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[3]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[4]).Within(5 * Tolerance);
        var seam = FindSeam(body, Point(native, 18));
        await Assert.That(body.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).Contains(firstRoundFace)).IsTrue();
        await Assert.That(body.GetEdgeSeamNormalAngle(seam) ?? double.PositiveInfinity).IsLessThan(1e-5);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_both_selected_edges_and_reported_faces_in_order_across_rebuilt_topology(bool swap)
    {
        var (source, _, _, _, _, _) = Prepare("forward");
        var bottom = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).Surface.ControlPoints.ToArray().All(p => p.Z == 0));
        (var divided, _) = source.SplitFaceByCurves(bottom, [new LineSegment3d(new(0, 1.45, 0), new(3, 1.9, 0))]) ??
            throw new InvalidOperationException("The box needs a split on each support.");
        var topEdge = FindEdge(divided, new(1.5, 0, 1));
        var bottomEdge = FindEdge(divided, new(1.5, 2, 0));
        var edges = swap ? new[] { bottomEdge, topEdge } : new[] { topEdge, bottomEdge };
        var cuts = (await SolidCoreReference.ReadObservations("tangent_rollover_insertion",
            "TEDTOOLKIT_TANGENT_ROLLOVER_INSERTION_REFERENCE"))["forward"];

        var built = ExactRoundBuilder.TryInsertOpenRounds(divided, edges, Radius, out var result, out var firstFaces);

        await Assert.That(built).IsTrue();
        await Assert.That(firstFaces.Count).IsEqualTo(2);
        await Assert.That(result!.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(6 - 2 * (6 - cuts[4])).Within(6 * Tolerance);
        var topSeamPoint = Point(cuts, 18);
        var bottomSeamPoint = new Point3d(topSeamPoint.X, 2 - topSeamPoint.Y, 1 - topSeamPoint.Z);
        var topSeam = FindSeam(result, topSeamPoint);
        var bottomSeam = FindSeam(result, bottomSeamPoint);
        await Assert.That(result.GetRadialEdgeUses(topSeam).ToArray().Any(use => use.Face == firstFaces[swap ? 1 : 0])).IsTrue();
        await Assert.That(result.GetRadialEdgeUses(bottomSeam).ToArray().Any(use => use.Face == firstFaces[swap ? 0 : 1])).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.015)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(divided.GetVolume(1e-9)).IsEqualTo(6).Within(Tolerance);
    }

    [Test]
    public async Task Should_refuse_a_batch_whose_later_selected_edge_is_cut_by_the_rollover()
    {
        var (source, guide, _, _, _, side) = Prepare("forward");
        var original = source.GetEdge(side);
        var built = ExactRoundBuilder.TryInsertOpenRounds(source, [guide, side], Radius, out var result, out var faces);
        await Assert.That(built).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.Count).IsEqualTo(0);
        await Assert.That(source.GetEdge(side)).IsEqualTo(original);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(6).Within(Tolerance);
    }

    private static BrepEdgeId FindSeam(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            body.ClosestPointOnEdge(id, point, Tolerance) is { Distance: <= Tolerance });
}
