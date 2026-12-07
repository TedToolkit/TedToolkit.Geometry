using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class MixedRoundTopologyTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_mixed_round_patches_along_the_native_inflection_edge(bool relocated)
    {
        var native = await ReadNative();
        var move = relocated ? Transform3d.Identity.Rotate(new(1, 2, -1), .61).Translate(new(90, -116, 82)) : Transform3d.Identity;
        var convex = ReadRound(native["round-0-net"]).Transform(move);
        var concave = ReadRound(native["round-1-net"]).Transform(move);
        if (relocated)
            concave = concave.ReverseV();
        var vertex = move.Transform(new Point3d(40, 0, 10));
        var normal = move.Transform(new Vector3d(0, 0, 1));
        var wall = move.Transform(new Vector3d(0, -1, 0));
        var support = new MixedCornerSupportFrame(vertex, normal, move.Transform(new Vector3d(1, 0, 0)), normal.Scale(-1),
            move.Transform(new Point3d(40, 8, 10)), wall, wall);
        await Assert.That(MixedRoundCorner.TryPrepareTopology(convex, concave, support, move.Transform(NativeRailSeed()),
            1e-7, out var corner, out _)).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(corner!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.Faces.Length).IsEqualTo(2);
        await Assert.That(restored.Vertices.Length).IsEqualTo(6);
        await Assert.That(restored.Edges.Length).IsEqualTo(7);
        await Assert.That(restored.Shells.Length).IsEqualTo(1);
        await Assert.That(restored.IsManifoldSolid).IsFalse();

        var nativeEdges = new Dictionary<int, BrepEdgeId>();
        var join = new BrepEdgeId((int)MixedCornerEdge.Inflection);
        var joinUses = new List<BrepEdgeUse>();
        for (var i = 0; i < 2; i++)
        {
            var face = restored.GetFace(new(i));
            await Assert.That(face.SurfaceLabel).IsTypeOf<MixedCornerFaceLabel>();
            var expected = native[$"patch-{i}-topology"];
            const int stride = 7;
            await Assert.That(expected.Length).IsEqualTo(4 * stride);
            var uses = restored.GetLoop(face.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo(4);
            var tolerance = native[$"round-{i}-corner-tolerance"][0];
            var offset = Enumerable.Range(0, uses.Length).Single(j =>
                restored.EvaluateEdgeUse(uses[0], 0).OffsetFrom(NativePoint(expected, j * stride + 1)).Length < tolerance);
            for (var j = 0; j < uses.Length; j++)
            {
                var use = uses[j];
                var row = (j + offset) % uses.Length * stride;
                var nativeId = (int)expected[row];
                if (!nativeEdges.TryAdd(nativeId, use.Edge))
                    await Assert.That(use.Edge).IsEqualTo(nativeEdges[nativeId]);
                await Assert.That(restored.EvaluateEdgeUse(use, 0).OffsetFrom(NativePoint(expected, row + 1)).Length)
                    .IsLessThan(tolerance);
                await Assert.That(restored.EvaluateEdgeUse(use, 1).OffsetFrom(NativePoint(expected, row + 4)).Length)
                    .IsLessThan(tolerance);
                for (var step = 0; step <= 16; step++)
                {
                    var t = step / 16d;
                    var uv = restored.EvaluateParameterCurve(use, t);
                    var world = restored.EvaluateEdgeUse(use, t);
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(world).Length).IsLessThan(2e-10);
                }
                if (use.Edge == join)
                    joinUses.Add(use);
            }
        }
        await Assert.That(nativeEdges.Count).IsEqualTo(7);
        await Assert.That(nativeEdges.Values.Distinct().Count()).IsEqualTo(7);
        await Assert.That(joinUses.Count).IsEqualTo(2);
        await Assert.That(joinUses[0].IsReversed).IsNotEqualTo(joinUses[1].IsReversed);
        await Assert.That(restored.GetRadialEdgeUses(join).Length).IsEqualTo(2);

        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var perimeter = mesh.EdgeVertices.Where((_, index) => index != join.Index).Sum(edge => edge.Length - 1);
        await Assert.That(mesh.EdgeVertices[join.Index].Length).IsGreaterThan(2);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.OpenEdges).IsEqualTo(perimeter);
        await Assert.That(measured.Euler).IsEqualTo(1);
        var seam = mesh.EdgeVertices[join.Index];
        for (var i = 1; i < seam.Length; i++)
        {
            var incident = mesh.Triangles.Where(triangle => ContainsVertex(triangle, seam[i - 1]) && ContainsVertex(triangle, seam[i]))
                .Select(triangle => triangle.Face).Order().ToArray();
            await Assert.That(incident).IsEquivalentTo(new[] { 0, 1 });
        }

        Point3d NativePoint(double[] row, int start) => move.Transform(new Point3d(row[start], row[start + 1], row[start + 2]));
        static bool ContainsVertex(MeshTriangle triangle, int vertex) => triangle.A == vertex || triangle.B == vertex || triangle.C == vertex;
    }
}
