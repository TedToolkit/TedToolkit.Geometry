using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("", false, 2d, 2d)]
    [Arguments("", true, 2d, 2d)]
    [Arguments("drafted-", false, 2d, 2d)]
    [Arguments("drafted-", true, 2d, 2d)]
    [Arguments("small-", false, .125, .25)]
    [Arguments("small-", true, .125, .25)]
    [Arguments("wide-", false, 5d, 5d)]
    [Arguments("wide-", true, 5d, 5d)]
    public async Task Should_generate_the_native_mixed_corner_from_the_original_solid(string prefix, bool rotated,
        double convexRadius, double concaveRadius)
    {
        var native = await ReadNative();
        var drafted = prefix == "drafted-";
        var settings = native[$"{prefix}ring-settings"];
        var angle = settings[0];
        var join = Point(settings, 1);
        var (body, frame) = await ReadTangentEndBody(rotated, drafted ? "drafted-mixed-source.stp" : "tangent-end-source.stp");
        var convex = FindTangentEndEdge(body, frame, join, Point(native[$"{prefix}ring-edge-convex"]));
        var concave = FindTangentEndEdge(body, frame, join, Point(native[$"{prefix}ring-edge-concave"]));

        const double tolerance = 1e-7;
        await Assert.That(ExactRoundBuilder.TryPrepareMixedRound(body, new(concave, concaveRadius), new(convex, convexRadius), tolerance, angle,
            out var preparation)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPrepareMixedRound(body, new(convex, 0), new(concave, 2), tolerance, angle,
            out var invalid)).IsFalse();
        await Assert.That(invalid).IsNull();

        var result = preparation!;
        await Assert.That(result.Convex.Section.Circle.Radius).IsEqualTo(convexRadius).Within(tolerance);
        await Assert.That(result.Concave.Section.Circle.Radius).IsEqualTo(concaveRadius).Within(tolerance);
        await Assert.That(frame.ToLocal(result.Placement.Convex.Crossing.Point).X).IsLessThan(join.X);
        var corner = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(result.Corner), validateTopology: true);
        await Assert.That(corner.Faces.Length).IsEqualTo(2);
        await Assert.That(corner.Edges.Length).IsEqualTo(7);
        await Assert.That(corner.Vertices.Length).IsEqualTo(6);
        await CheckRoundChart(result.Convex.Surface, 0);
        await CheckRoundChart(result.Concave.Surface, 1);
        await CheckCornerBoundary(0);
        await CheckCornerBoundary(1);
        await Assert.That(ExactRoundBuilder.TryTrimMixedBlend(body, result, tolerance, out var trimmed)).IsTrue();
        var shape = trimmed!;
        var record = BrepConverter.ToRecordWithRadialUses(shape.Shell);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(sheet.Faces.Length).IsEqualTo(4);
        await Assert.That(sheet.Edges.Length).IsEqualTo(13);
        await Assert.That(sheet.Vertices.Length).IsEqualTo(10);
        await Assert.That(sheet.Shells.Length).IsEqualTo(1);
        await CheckTrimmedRound(sheet, 0, shape.Convex, MixedCornerEdge.ConvexTrim);
        await CheckTrimmedRound(sheet, 1, shape.Concave, MixedCornerEdge.ConcaveTrim);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.04));
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        var perimeter = mesh.EdgeVertices.Where((_, i) => sheet.GetRadialEdgeUses(new(i)).Length == 1).Sum(edge => edge.Length - 1);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.OpenEdges).IsEqualTo(perimeter);
        await Assert.That(measures.Euler).IsEqualTo(1);

        async Task CheckRoundChart(BSplineSurface actual, int index)
        {
            var reference = ReadRound(native[$"{prefix}round-{index}-net"]).Transform(Transform3d.FromFrame(frame));
            var projector = new SurfaceProjector(actual);
            // The extension can start at a different station on the drafted straight guide.
            if (!drafted || index == 1)
                for (var u = 0; u <= 1; u++)
                for (var v = 0; v <= 1; v++)
                    await Assert.That(actual.Evaluate(u, v).OffsetFrom(reference.Evaluate(u, v)).Length).IsLessThan(tolerance);
            foreach (var u in new[] { .1, .3, .5, .7, .9 })
            foreach (var v in new[] { 0d, .25, .5, .75, 1 })
            {
                var (point, du, dv) = reference.EvaluateWithDerivatives(u, v);
                await Assert.That(projector.TryProject(point, out var hit, tolerance / 8, new Point2d(u, v))).IsTrue();
                var (_, tu, tv) = actual.EvaluateWithDerivatives(hit.Parameters.X, hit.Parameters.Y);
                var nativeNormal = du.Cross(dv);
                var managedNormal = tu.Cross(tv);
                await Assert.That(nativeNormal.Divide(nativeNormal.Length).Cross(managedNormal.Divide(managedNormal.Length)).Length)
                    .IsLessThan(tolerance);
            }
        }

        async Task CheckCornerBoundary(int index)
        {
            var samples = native[$"{prefix}patch-{index}-topology"];
            var patch = corner.GetFace(new(index));
            var uses = corner.GetLoop(patch.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo(4);
            var bound = native[$"{prefix}round-{index}-corner-tolerance"][0];
            for (var i = 0; i < samples.Length; i += 7)
            {
                var start = frame.ToWorld(Point(samples, i + 1));
                var end = frame.ToWorld(Point(samples, i + 4));
                await Assert.That(uses.Count(use => corner.EvaluateEdgeUse(use, 0).OffsetFrom(start).Length < bound &&
                    corner.EvaluateEdgeUse(use, 1).OffsetFrom(end).Length < bound)).IsEqualTo(1);
            }

            var definition = ((MixedCornerFaceLabel)patch.SurfaceLabel!).Definition;
            var round = index == 0 ? result.Convex.Surface : result.Concave.Surface;
            for (var i = 0; i <= 16; i++)
            {
                var t = i / 16d;
                var alongU = (index == 0) != definition.Transposed;
                var (point, du, dv) = alongU ? patch.Surface.EvaluateWithDerivatives(t, 0) :
                    patch.Surface.EvaluateWithDerivatives(0, t);
                var uv = definition.RoundParameters.Evaluate(t);
                var (contact, ru, rv) = round.EvaluateWithDerivatives(uv.X, uv.Y);
                await Assert.That(point.OffsetFrom(contact).Length).IsLessThan(tolerance / 8);
                var patchNormal = du.Cross(dv);
                var roundNormal = ru.Cross(rv);
                await Assert.That(patchNormal.Divide(patchNormal.Length).Cross(roundNormal.Divide(roundNormal.Length)).Length)
                    .IsLessThan(tolerance);
            }
        }

        async Task CheckTrimmedRound(Brep shell, int index, MixedRoundTrimmedEnd end, MixedCornerEdge contact)
        {
            var samples = native[$"{prefix}patch-{index}-round-topology"];
            var bound = native[$"{prefix}round-{index}-corner-tolerance"][0];
            var patch = shell.GetFace(new(index));
            var face = shell.GetFace(new(index + 2));
            var first = new BrepFaceUse(new(index + 2), face.FirstSideIsReversed);
            var uses = Enumerable.Range(0, 4).Select(i => shell.GetLoopEdgeUse(first, face.Loops[0], i)).ToArray();
            var shared = new BrepEdgeId((int)contact);
            var join = uses.Single(use => use.Edge == shared);
            var other = shell.GetLoop(patch.Loops[0]).Edges.ToArray().Single(use => use.Edge == shared);
            await Assert.That(join.IsReversed).IsNotEqualTo(other.IsReversed ^ patch.FirstSideIsReversed);
            await Assert.That(shell.GetRadialEdgeUses(shared).Length).IsEqualTo(2);
            for (var i = 0; i < samples.Length; i += 7)
            {
                var a = frame.ToWorld(Point(samples, i + 1));
                var b = frame.ToWorld(Point(samples, i + 4));
                await Assert.That(uses.Count(use =>
                {
                    var from = shell.EvaluateEdgeUse(use, 0);
                    var to = shell.EvaluateEdgeUse(use, 1);
                    return Close(from, to, a, b) || Close(from, to, b, a);
                })).IsEqualTo(1);
            }
            foreach (var use in uses)
                for (var i = 0; i <= 16; i++)
                {
                    var fraction = i / 16d;
                    var uv = shell.EvaluateParameterCurve(use, fraction);
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(shell.EvaluateEdgeUse(use, fraction)).Length)
                        .IsLessThan(tolerance);
                }
            var rib = (BSplineCurve)shell.GetEdge(end.Rib).Curve;
            var points = native[$"{prefix}patch-{index}-rib"];
            for (var i = 0; i < points.Length; i += 3)
            {
                var target = frame.ToWorld(Point(points, i));
                var hit = rib.SolvePoint(target, new(SingleResult: true)).Single();
                await Assert.That(hit.Distance).IsLessThan(bound);
            }
            for (var i = 0; i <= 16; i++)
            {
                var t = rib.DomainStart + i / 16d * (rib.DomainEnd - rib.DomainStart);
                var uv = end.CapParameters.Evaluate(t);
                await Assert.That(end.CapSupport.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(rib.Evaluate(t)).Length)
                    .IsLessThan(tolerance);
            }

            bool Close(Point3d a, Point3d b, Point3d c, Point3d d) =>
                a.OffsetFrom(c).Length < bound && b.OffsetFrom(d).Length < bound;
        }

        static Point3d Point(double[] row, int i = 0) => new(row[i], row[i + 1], row[i + 2]);
    }
}
