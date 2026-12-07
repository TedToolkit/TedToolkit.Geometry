using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_identify_the_native_mixed_ring_on_the_original_solid(bool drafted, bool rotated)
    {
        var native = await ReadNative();
        var prefix = drafted ? "drafted-ring" : "ring";
        var settings = native[$"{prefix}-settings"];
        var angle = settings[0];
        var join = Point(settings, 1);
        var (body, frame) = await ReadTangentEndBody(rotated, drafted ? "drafted-mixed-source.stp" : "tangent-end-source.stp");
        var convex = FindTangentEndEdge(body, frame, join, Point(native[$"{prefix}-edge-convex"]));
        var concave = FindTangentEndEdge(body, frame, join, Point(native[$"{prefix}-edge-concave"]));
        var seam = FindTangentEndEdge(body, frame, join, Point(native[$"{prefix}-edge-seam"]));
        var beyondRow = native[$"{prefix}-edge-beyond"];
        BrepEdgeId? beyond = beyondRow.Length == 3 ? FindTangentEndEdge(body, frame, join, Point(beyondRow)) : null;
        await Assert.That(beyond.HasValue).IsEqualTo(drafted);
        const double tolerance = 1e-7;
        await Assert.That(ExactRoundBuilder.TryReadMixedRoundRing(body, convex, concave, tolerance, angle, out var ring)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryReadMixedRoundRing(body, concave, convex, tolerance, angle, out var reversed)).IsTrue();
        await Assert.That(ring).IsEqualTo(reversed);
        await Assert.That(ring.Convex).IsEqualTo(convex);
        await Assert.That(ring.Concave).IsEqualTo(concave);
        await Assert.That(ring.Seam).IsEqualTo(seam);
        await Assert.That(ring.Beyond).IsEqualTo(beyond);
        await Assert.That(frame.ToLocal(body.GetVertex(ring.Vertex).Point).OffsetFrom(join).Length).IsLessThan(tolerance);
        await CheckFace(ring.Common, native[$"{prefix}-face-common"]);
        await CheckFace(ring.ConvexWall, native[$"{prefix}-face-convex-wall"]);
        await CheckFace(ring.ConcaveWall, native[$"{prefix}-face-concave-wall"]);

        await Assert.That(ExactRoundBuilder.TryReadMixedRoundRing(body, convex, seam, tolerance, angle, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryReadMixedRoundRing(body, concave, seam, tolerance, angle, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryReadMixedRoundRing(body, convex, convex, tolerance, angle, out _)).IsFalse();
        if (!drafted)
            await CheckMixedRingSupport(body, frame, ring, tolerance);

        async Task CheckFace(BrepFaceId id, double[] row)
        {
            var vertices = new HashSet<BrepVertexId>();
            foreach (var loop in body.GetFace(id).Loops)
                foreach (var use in body.GetLoop(loop).Edges)
                {
                    var edge = body.GetEdge(use.Edge);
                    vertices.Add(edge.StartVertex!.Value);
                    vertices.Add(edge.EndVertex!.Value);
                }
            await Assert.That(vertices.Count).IsEqualTo(row.Length / 3);
            for (var i = 0; i < row.Length; i += 3)
            {
                var point = Point(row, i);
                await Assert.That(vertices.Count(vertex => frame.ToLocal(body.GetVertex(vertex).Point).OffsetFrom(point).Length < tolerance))
                    .IsEqualTo(1);
            }
        }

        static Point3d Point(double[] values, int i = 0) => new(values[i], values[i + 1], values[i + 2]);
    }

    private static async Task CheckMixedRingSupport(Brep body, Frame3d frame, MixedRoundRing ring, double tolerance)
    {
        // The source topology supplies the normals and directions for the corner ribbons.
        await Assert.That(ExactRoundBuilder.TryReadMixedRoundSupport(body, ring, tolerance, out var support)).IsTrue();
        await Assert.That(frame.ToLocal(support.ConcaveAxisPoint).OffsetFrom(new(40, 8, 10)).Length).IsLessThan(tolerance);
        await Assert.That(frame.ToLocal(support.CommonNormal).Subtract(new(0, 0, 1)).Length).IsLessThan(tolerance);
        await Assert.That(frame.ToLocal(support.AlongConvexEdge).Subtract(new(1, 0, 0)).Length).IsLessThan(tolerance);
        await Assert.That(frame.ToLocal(support.Seam).Subtract(new(0, 0, -1)).Length).IsLessThan(tolerance);
        await Assert.That(frame.ToLocal(support.ConvexWallNormal).Subtract(new(0, -1, 0)).Length).IsLessThan(tolerance);
        await Assert.That(frame.ToLocal(support.ConcaveWallNormal).Subtract(new(0, -1, 0)).Length).IsLessThan(tolerance);
    }
}
