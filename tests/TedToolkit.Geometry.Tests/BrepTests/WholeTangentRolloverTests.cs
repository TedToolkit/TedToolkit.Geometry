using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class WholeTangentRolloverTests
{
    private const double Radius = .35;
    private const double Tolerance = 1e-6;

    /// <summary>Verifies the full-span support decision and closest tangent-edge seed against SolidCore.</summary>
    [Test]
    [Arguments("narrow")]
    [Arguments("opposed")]
    [Arguments("wide")]
    [Arguments("same-width")]
    [Arguments("short-edge")]
    [Arguments("diagonal")]
    [Arguments("both-planar")]
    public async Task Should_match_the_native_guide_section_and_edge_seed(string key)
    {
        var (body, guide, seam, near, far, wall) = Prepare(key);
        var expected = await ReadReference(key);
        var offsets = new BrepBlendEdgeOffsets(guide, near, ReadOffset(body, near, new(0, 0, -1)),
            wall, ReadOffset(body, wall, new(0, 1, 0)));

        await Assert.That(body.TrySelectWholeTangentRollover(offsets, out var selection)).IsTrue();
        WholeTangentRolloverSupport? first = expected[0] == 1 ? new(seam, far, expected[2] == 1) : null;
        await Assert.That(selection.First).IsEqualTo(first);
        await Assert.That(selection.Second.HasValue).IsEqualTo(expected[1] == 1);
        if (key == "both-planar")
        {
            var otherSeam = FindEdge(body, new(1.5, 0, .82));
            var otherFace = body.GetRadialEdgeUses(otherSeam).ToArray().Single(use => use.Face != wall).Face;
            await Assert.That(selection.Second).IsEqualTo(new WholeTangentRolloverSupport(otherSeam, otherFace, false));
        }
        var reversed = new BrepBlendEdgeOffsets(guide, wall, offsets.SecondOffset, near, offsets.FirstOffset);
        await Assert.That(body.TrySelectWholeTangentRollover(reversed, out var otherOrder)).IsTrue();
        await Assert.That(otherOrder).IsEqualTo(new WholeTangentRolloverSelection(selection.Second, selection.First));

        var guidePoint = new Point3d(1.1, 0, 1);
        var seed = body.ClosestPointOnTangentRolloverEdge(near, far, guidePoint);
        await Assert.That(seed.HasValue).IsTrue();
        await Assert.That(seed!.Value.Point.OffsetFrom(new(expected[3], expected[4], expected[5])).Length)
            .IsLessThanOrEqualTo(Tolerance);
        await Assert.That(body.ClosestPointOnTangentRolloverEdge(near, wall, guidePoint)).IsNull();
    }

    /// <summary>Verifies that the public round operation closes the solid and consumes the narrow support.</summary>
    [Test]
    [Arguments("narrow")]
    [Arguments("opposed")]
    [Arguments("both-planar")]
    public async Task Should_insert_the_full_length_round_and_preserve_manifold_topology(string key)
    {
        var (source, guide, _, _, _, _) = Prepare(key);
        var expected = await ReadReference(key);

        var built = ExactRoundBuilder.TryInsertOpenRound(source, guide, Radius, out var result, out var round);

        await Assert.That(built).IsTrue().Because(key);
        var body = result!;
        await Assert.That(body.IsManifoldSolid).IsEqualTo(expected[11] == 1);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[6]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[7]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[8]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[9]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[10]).Within(5 * Tolerance);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(6).Within(Tolerance);
        var surface = body.GetFace(round).Surface;
        var uv = surface.ActiveSurfaceBounds.Midpoint;
        var mid = surface.Evaluate(uv.X, uv.Y);
        await Assert.That(double.Hypot(mid.Y - Radius, mid.Z - (1 - Radius))).IsEqualTo(Radius).Within(Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.015)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    private static async Task<double[]> ReadReference(string key) =>
        (await SolidCoreReference.ReadObservations("whole_tangent_rollover", "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE"))[key];

    private static (Brep Body, BrepEdgeId Guide, BrepEdgeId Seam, BrepFaceId Near, BrepFaceId Far, BrepFaceId Wall) Prepare(string key)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var top = CliffRolloverRailTests.FindTopUse(source, 0).Face;
        var (y0, y1) = key switch
        {
            "wide" => (.55, .55),
            "same-width" => (Radius, Radius),
            "diagonal" => (.55, .1),
            _ => (.18, .18),
        };
        (var body, var parts) = source.SplitFaceByCurves(top, [new LineSegment3d(new(0, y0, 1), new(3, y1, 1))]) ??
            throw new InvalidOperationException("The fixture needs two tangent top supports.");
        var guide = FindEdge(body, new(1.5, 0, 1));
        var seam = FindEdge(body, new(1.5, (y0 + y1) / 2, 1));
        var sources = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).ToArray();
        var near = parts.Single(part => sources.Contains(part.Face)).Face;
        var far = parts.Single(part => part.Face != near).Face;
        var wall = sources.Single(face => face != near);
        if (key == "both-planar")
        {
            var division = body.SplitFaceByCurves(wall, [new LineSegment3d(new(0, 0, .82), new(3, 0, .82))]) ??
                throw new InvalidOperationException("The fixture needs two tangent wall supports.");
            body = division.Body;
            wall = body.GetRadialEdgeUses(guide).ToArray().Single(use => use.Face != near).Face;
        }
        if (key == "opposed")
            body = BrepStitcher.FlipFaces(body, [far]);
        if (key == "short-edge")
        {
            var edge = body.GetEdge(seam);
            var t = edge.Interval.Evaluate(.45);
            var vertex = new BrepVertexId(body.Vertices.Length);
            BrepVertex[] vertices = [.. body.Vertices, new(edge.Curve.Evaluate(t)) { Tolerance = edge.Tolerance }];
            body = body.ApplyBoundarySplits(vertices, new() { [seam] = [(t, vertex)] }, default,
                preserveMatchedTrimParameters: true).Body;
        }
        return (body, guide, seam, near, far, wall);
    }

    private static double ReadOffset(Brep body, BrepFaceId face, Vector3d material)
    {
        var surface = body.GetFace(face).Surface;
        var uv = surface.ActiveSurfaceBounds.Midpoint;
        var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
        return Math.CopySign(Radius, du.Cross(dv).Dot(material));
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d midpoint) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < Tolerance;
        });
}
