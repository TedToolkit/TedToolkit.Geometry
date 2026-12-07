using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryGetBlendRolloverStepTests
{
    [Test]
    [Arguments("plane", false)]
    [Arguments("plane", true)]
    [Arguments("quadratic", false)]
    [Arguments("outside", false)]
    public async Task Should_sew_the_trimmed_segmented_corner_like_the_pinned_side_recovery(string key, bool reverse)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var top = CliffRolloverRailTests.FindTopUse(source, 0).Face;
        var first = new BlendRolloverRail(top, MakeRail("corner"));
        var second = new BlendRolloverRail(top, MakeRail("retained"));
        await Assert.That(source.TryAnalyzeBlendRollover(first, second, false, out var analysis)).IsTrue();
        await Assert.That(analysis!.Kind).IsEqualTo(BlendRolloverKind.Segmented);
        var a = new BlendRolloverSideSearch(first, analysis.First, MakeUv(0));
        var b = new BlendRolloverSideSearch(second, analysis.Second, MakeUv(0));
        await Assert.That(source.TryGetBlendRolloverStep(Blend, a, b, true, new(1, 0), out var step)).IsTrue();
        var corner = step.Next.Corner!.Value;
        if (reverse)
        {
            var face = source.GetFace(corner.Use.Face);
            var edge = source.GetLoop(face.Loops[corner.Use.LoopIndex]).GetTrim(corner.Use.TrimIndex).Edge!.Value;
            var oppositeUse = source.GetRadialEdgeUses(edge).ToArray().Single(use => use != corner.Use);
            var reverseLoop = oppositeUse.IsUpper != (source.GetEdge(edge).StartVertex == corner.Vertex);
            step = step with { Next = step.Next with { Corner = new(oppositeUse, reverseLoop, corner.Vertex) } };
        }

        var patch = MakeSegmentedCliffSurface(key);
        var native = (await SolidCoreReference.ReadObservations("segmented_cliff_insertion",
            "TEDTOOLKIT_SEGMENTED_CLIFF_INSERTION_REFERENCE"))[key];
        var result = source.TryReplaceBlendCliffCornerByTrimming(patch, step, out var edited);

        await Assert.That(result).IsEqualTo(native[0] == 1).Because(key);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(6).Within(Tolerance);
        if (!result)
        {
            await Assert.That(edited).IsNull();
            return;
        }
        var record = BrepConverter.ToRecordWithRadialUses(edited!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.Vertices.ToArray().All(v => v.Point.OffsetFrom(new(3, 0, 1)).Length > Tolerance)).IsTrue();
        var measures = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[5]).Within(5 * Tolerance);
        await Assert.That(measures.Volume).IsEqualTo(native[6]).Within(5 * Tolerance);
        var contacts = Enumerable.Range(0, 3).Select(i => ReadPoint(native, 10 + i * 3)).ToArray();
        var rails = Enumerable.Range(0, 3).Select(i => ReadCliffRail(body, contacts[i], contacts[(i + 1) % 3])).ToArray();
        var cap = body.GetRadialEdgeUses(rails[0]).ToArray().Select(use => use.Face).ToHashSet();
        foreach (var rail in rails.Skip(1))
            cap.IntersectWith(body.GetRadialEdgeUses(rail).ToArray().Select(use => use.Face));
        await Assert.That(cap.Count).IsEqualTo(1);
        var areas = new List<double>();
        foreach (var rail in rails)
        {
            var edge = body.GetEdge(rail);
            var p = edge.Curve.Evaluate(edge.Interval.Evaluate(.37));
            var uses = body.GetRadialEdgeUses(rail).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in uses)
            {
                var fraction = use.IsUpper ? .63 : .37;
                await Assert.That(body.TryEvaluateEdgeUseUv(use, new(use.Face, false), fraction, out var uv)).IsTrue();
                await AssertNear(body.GetFace(use.Face).Surface.Evaluate(uv.Point.X, uv.Point.Y), p);
            }
            areas.Add(body.GetFaceArea(uses.Single(use => use.Face != cap.Single()).Face, 1e-8));
        }
        areas.Sort();
        for (var i = 0; i < areas.Count; i++)
            await Assert.That(areas[i]).IsEqualTo(native[7 + i]).Within(4 * Tolerance);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo((int)native[4]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    private static BSplineSurface MakeSegmentedCliffSurface(string key)
    {
        double[] heights = key switch
        {
            "quadratic" => [2.25, 1.2, .55],
            "outside" => [2.45, 1.25],
            _ => [1.8, .6],
        };
        var degree = heights.Length - 1;
        var points = new Point3d[2 * heights.Length];
        for (var i = 0; i < heights.Length; i++)
        {
            var x = 3d * i / degree;
            points[2 * i] = new(x, 0, heights[i]);
            points[2 * i + 1] = new(x, 2, heights[i] + 1);
        }
        return new(degree, 1, points, degree == 1 ? [0, 0, 3, 3] : [0, 0, 0, 3, 3, 3], [0, 0, 2, 2]);
    }

    private static BrepEdgeId ReadCliffRail(Brep body, Point3d a, Point3d b) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            var start = edge.Curve.Evaluate(edge.Interval.Min);
            var end = edge.Curve.Evaluate(edge.Interval.Max);
            return start.OffsetFrom(a).Length <= Tolerance && end.OffsetFrom(b).Length <= Tolerance ||
                start.OffsetFrom(b).Length <= Tolerance && end.OffsetFrom(a).Length <= Tolerance;
        });
}
