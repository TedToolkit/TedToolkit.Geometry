using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryReplaceGuideFaceByTrimmingCliffSidesTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Compares trimmed original sides, cap rails, and the sewn solid with the pinned calls.</summary>
    [Test]
    [Arguments("plane", false)]
    [Arguments("reverse", true)]
    [Arguments("quadratic", false)]
    [Arguments("above-corners", false)]
    public async Task Should_close_the_trimmed_sides_like_the_pinned_rollover(string key, bool reverse)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var first = CliffRolloverRailTests.FindTopUse(source, reverse ? 2 : 0);
        var blend = MakeBlend(key);
        var native = (await SolidCoreReference.ReadObservations("trimmed_cliff_rollover",
            "TEDTOOLKIT_TRIMMED_CLIFF_ROLLOVER_REFERENCE"))[key];

        var built = source.TryReplaceGuideFaceByTrimmingCliffSides(blend, first, out var result, reverse, Tolerance);

        await Assert.That(built).IsEqualTo(native[0] == 1).Because(key);
        if (!built)
        {
            await Assert.That(result).IsNull();
            return;
        }

        var record = BrepConverter.ToRecordWithRadialUses(result!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        var sideCount = (int)native[1];
        var edges = new BrepEdgeId[sideCount];
        var cap = new HashSet<BrepFaceId>();
        for (var i = 0; i < sideCount; i++)
        {
            var j = 2 + 16 * i;
            var id = edges[i] = FindEdge(body, ReadPoint(native, j), ReadPoint(native, j + 12));
            var neighbors = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(neighbors.Length).IsEqualTo(2);
            if (i == 0)
                cap.UnionWith(neighbors.Select(use => use.Face));
            else
                cap.IntersectWith(neighbors.Select(use => use.Face));
            var edge = body.GetEdge(id);
            for (var sample = 0; sample < 5; sample++)
            {
                var probe = ReadPoint(native, j + 3 * sample);
                var hit = body.ClosestPointOnEdge(id, probe, Tolerance);
                await Assert.That(hit).IsNotNull();
                await Assert.That(hit!.Value.Distance).IsLessThanOrEqualTo(Tolerance);
                var t = hit.Value.EdgeParameter!.Value;
                foreach (var use in neighbors)
                {
                    var face = body.GetFace(use.Face);
                    var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    var uv = trim.ParameterCurve.Evaluate(t);
                    var p = face.Surface.Evaluate(uv.X, uv.Y);
                    await Assert.That(p.OffsetFrom(edge.Curve.Evaluate(t)).Length).IsLessThanOrEqualTo(Tolerance);
                }
            }
        }
        await Assert.That(cap.Count).IsEqualTo(1);
        for (var i = 0; i < sideCount; i++)
        {
            var side = body.GetRadialEdgeUses(edges[i]).ToArray().Single(use => use.Face != cap.Single()).Face;
            await Assert.That(body.GetFaceArea(side, 1e-8)).IsEqualTo(native[17 + i * 16]).Within(3 * Tolerance);
        }
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[^6]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[^5]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[^4]);
        var measured = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native[^2]).Within(5 * Tolerance);
        await Assert.That(measured.Volume).IsEqualTo(native[^1]).Within(5 * Tolerance);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo((int)native[^3]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        await Assert.That(source.GetVolume()).IsEqualTo(6).Within(Tolerance);
    }

    private static BSplineSurface MakeBlend(string key) => key == "quadratic"
        ? new(2, 1, [new(0, 0, .4), new(0, 2, .4), new(1.5, 0, .4),
            new(1.5, 2, .4), new(3, 0, .85), new(3, 2, .85)], [0, 0, 0, 3, 3, 3], [0, 0, 2, 2])
        : new PlanarSurface3d(new(0, 0, key == "above-corners" ? 1.3 : .75), new(1, 0, 0), new(0, 1, 0))
            .CreatePatch(new(0, 0, 3, 2));

    private static BrepEdgeId FindEdge(Brep body, Point3d first, Point3d last) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            var start = edge.Curve.Evaluate(edge.Interval.Min);
            var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            return Near(start, first) && Near(end, last) || Near(start, last) && Near(end, first);
        });

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 2 * Tolerance;
    private static Point3d ReadPoint(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);
}
