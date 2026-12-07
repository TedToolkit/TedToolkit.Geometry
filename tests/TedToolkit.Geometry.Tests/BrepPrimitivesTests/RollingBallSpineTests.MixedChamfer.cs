using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("chamfer", false, 2d, 2d)]
    [Arguments("chamfer", true, 2d, 2d)]
    [Arguments("unequal-chamfer", false, 1.25, 2d)]
    [Arguments("unequal-chamfer", true, 1.25, 2d)]
    [Arguments("drafted-chamfer", false, 2d, 2d)]
    [Arguments("drafted-chamfer", true, 2d, 2d)]
    public async Task Should_insert_both_mixed_chamfers_on_the_sharp_solid(string prefix, bool rotated, double convexOffset,
        double concaveOffset)
    {
        var native = await ReadNative();
        var drafted = prefix == "drafted-chamfer";
        var ring = drafted ? "drafted-ring" : "ring";
        var settings = native[$"{ring}-settings"];
        var (body, frame) = await ReadTangentEndBody(rotated, drafted ? "drafted-mixed-source.stp" : "tangent-end-source.stp");
        var vertex = Point(settings, 1);
        var convex = FindTangentEndEdge(body, frame, vertex, Point(native[$"{ring}-edge-convex"]));
        var concave = FindTangentEndEdge(body, frame, vertex, Point(native[$"{ring}-edge-concave"]));
        const double tolerance = 1e-7;
        await Assert.That(ExactRoundBuilder.TryPrepareMixedChamfer(body, concave, concaveOffset, convex, convexOffset, tolerance, settings[0],
            out var preparation)).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(preparation!.Corner);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var corner = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(corner.Faces.Length).IsEqualTo(2);
        await Assert.That(corner.Edges.Length).IsEqualTo(7);
        await Assert.That(corner.Vertices.Length).IsEqualTo(6);
        var shared = new BrepEdgeId((int)MixedCornerEdge.Inflection);
        await Assert.That(corner.GetRadialEdgeUses(shared).Length).IsEqualTo(2);
        var chart = preparation.ChamferCharts!.Value;
        await CheckFace(0, chart.Convex);
        await CheckFace(1, chart.Concave);
        var lower = corner.GetFace(new(0)).Surface;
        await Assert.That(ExactRoundBuilder.TryReadMixedRoundSupport(body, preparation.Ring, tolerance, out var frameAtCorner)).IsTrue();
        await Assert.That(lower.ControlPoints.ToArray().Min(p => -p.OffsetFrom(frameAtCorner.Vertex).Dot(frameAtCorner.ConvexWallNormal)))
            .IsGreaterThanOrEqualTo(-1e-10);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var perimeter = mesh.EdgeVertices.Where((_, i) => i != shared.Index).Sum(edge => edge.Length - 1);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.OpenEdges).IsEqualTo(perimeter);
        await Assert.That(measured.Euler).IsEqualTo(1);

        await Assert.That(ExactRoundBuilder.TryTrimMixedBlend(body, preparation, tolerance, out var trimming)).IsTrue();
        await CheckEnd(0, trimming!.Convex);
        await CheckEnd(1, trimming.Concave);
        var first = new BrepEdgeChamfer(rotated ? concave : convex, rotated ? concaveOffset : convexOffset);
        var second = new BrepEdgeChamfer(rotated ? convex : concave, rotated ? convexOffset : concaveOffset);
        await Assert.That(ExactRoundBuilder.TryInsertMixedChamfer(body, first, second, out var inserted)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertMixedChamfer(body, first, first, out var repeated)).IsFalse();
        await Assert.That(repeated).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertMixedChamfer(body, new(convex, 50), new(concave, concaveOffset), out var consumed)).IsFalse();
        await Assert.That(consumed).IsNull();
        await Assert.That(() => ExactRoundBuilder.TryInsertMixedChamfer(body, new(convex, 0), new(concave, 2), out _))
            .Throws<ArgumentOutOfRangeException>();

        var solidRecord = BrepConverter.ToRecordWithRadialUses(inserted!);
        solidRecord.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(solidRecord, validateTopology: true);
        var referenceBody = native[$"{prefix}-body"];
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(solid.Faces.Length - body.Faces.Length).IsEqualTo((int)referenceBody[0]);
        await Assert.That(solid.Edges.Length - body.Edges.Length).IsEqualTo((int)referenceBody[1]);
        await Assert.That(solid.Vertices.Length - body.Vertices.Length).IsEqualTo((int)referenceBody[2]);
        var measures = BrepOperations.Measure(solidRecord, 1e-9);
        var areaChange = measures.SurfaceArea - body.GetSurfaceArea(1e-9);
        var volumeChange = measures.Volume - body.GetVolume(1e-9);
        var patchArea = Enumerable.Range(0, solid.Faces.Length)
            .Where(i => solid.Faces[i].SurfaceLabel is MixedCornerFaceLabel).Sum(i => solid.GetFaceArea(new(i), 1e-9));
        var nativePatchArea = native[$"{prefix}-0-area"][0] + native[$"{prefix}-1-area"][0];
        await Assert.That(areaChange - patchArea).IsEqualTo(referenceBody[3] - nativePatchArea).Within(3.5e-5);
        await Assert.That(areaChange).IsEqualTo(referenceBody[3]).Within(5e-4);
        await Assert.That(volumeChange).IsEqualTo(referenceBody[4]).Within(2.5e-4);
        var solidMesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(solidRecord, new BrepTessellationOptions(.025)));
        await Assert.That(solidMesh.OpenEdges).IsEqualTo(0);
        await Assert.That(solidMesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(solidMesh.Euler).IsEqualTo(2);

        async Task CheckEnd(int index, MixedRoundTrimmedEnd end)
        {
            var sheet = trimming.Shell;
            var face = sheet.GetFace(new(index + 2));
            var uses = sheet.GetLoop(face.Loops[0]).Edges.ToArray();
            var topology = native[$"{prefix}-{index}-round-topology"];
            var bound = native[$"{prefix}-{index}-definition"][3];
            for (var i = 0; i < topology.Length; i += 7)
            {
                var start = frame.ToWorld(Point(topology, i + 1));
                var finish = frame.ToWorld(Point(topology, i + 4));
                await Assert.That(uses.Count(use =>
                {
                    var from = sheet.EvaluateEdgeUse(use, 0);
                    var to = sheet.EvaluateEdgeUse(use, 1);
                    return Matches(from, start) && Matches(to, finish) || Matches(from, finish) && Matches(to, start);
                })).IsEqualTo(1);
            }
            var rib = (BSplineCurve)sheet.GetEdge(end.Rib).Curve;
            var points = native[$"{prefix}-{index}-rib"];
            for (var i = 0; i < points.Length; i += 3)
            {
                var hit = rib.SolvePoint(frame.ToWorld(Point(points, i)), new(SingleResult: true)).Single();
                await Assert.That(hit.Distance).IsLessThan(bound);
            }
            foreach (var use in uses)
                for (var i = 0; i <= 16; i++)
                {
                    var t = i / 16d;
                    var uv = sheet.EvaluateParameterCurve(use, t);
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(sheet.EvaluateEdgeUse(use, t)).Length)
                        .IsLessThan(tolerance);
                }

            bool Matches(Point3d a, Point3d b) => a.OffsetFrom(b).Length < bound;
        }

        async Task CheckFace(int index, BSplineSurface support)
        {
            var face = corner.GetFace(new(index));
            var definition = ((MixedCornerFaceLabel)face.SurfaceLabel!).Definition;
            await Assert.That(definition.IsChamfer).IsTrue();
            var reference = ReadRound(native[$"{prefix}-{index}-support"]);
            var projector = new SurfaceProjector(support);
            // The drafted straight support can use a different extension length.
            var margin = drafted && index == 0 ? 1 : 0;
            for (var i = margin; i <= 6 - margin; i++)
            for (var j = 0; j <= 2; j++)
            {
                var u = i / 6d;
                var v = j / 2d;
                var point = reference.Evaluate(reference.ActiveSurfaceBounds.U.Evaluate(u), v);
                await Assert.That(projector.TryProject(frame.ToWorld(point), out _, tolerance, new(u, index == 0 ? 1 - v : v))).IsTrue();
            }

            var info = native[$"{prefix}-{index}-definition"];
            var topology = native[$"{prefix}-{index}-topology"];
            var uses = corner.GetLoop(face.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo(4);
            for (var i = 0; i < topology.Length; i += 7)
            {
                var start = frame.ToWorld(Point(topology, i + 1));
                var end = frame.ToWorld(Point(topology, i + 4));
                await Assert.That(uses.Count(use => corner.EvaluateEdgeUse(use, 0).OffsetFrom(start).Length < info[3] &&
                    corner.EvaluateEdgeUse(use, 1).OffsetFrom(end).Length < info[3])).IsEqualTo(1);
            }

            var onSurface = new SurfaceProjector(face.Surface);
            var nativePatch = ReadRound(native[$"{prefix}-{index}-form"]);
            for (var i = 1; i <= 3; i++)
            for (var j = 1; j <= 3; j++)
            {
                var u = i / 4d;
                var v = j / 4d;
                var rawU = info[2] != 0 ? v : u;
                var rawV = info[2] != 0 ? u : v;
                Point2d seed = definition.Transposed ? new(rawV, rawU) : new(rawU, rawV);
                await Assert.That(onSurface.TryProject(frame.ToWorld(nativePatch.Evaluate(u, v)), out _, 2e-3, seed)).IsTrue();
            }
            for (var i = 0; i <= 12; i++)
            {
                var t = i / 12d;
                var uv = definition.RoundParameters.Evaluate(t);
                var edge = definition.Ribbons[definition.TrimSide].Boundary.Evaluate(t);
                await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(edge).Length).IsLessThan(tolerance / 8);
            }
        }

        static Point3d Point(double[] row, int start = 0) => new(row[start], row[start + 1], row[start + 2]);
    }
}
