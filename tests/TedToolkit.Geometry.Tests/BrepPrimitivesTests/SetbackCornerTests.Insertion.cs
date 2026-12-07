using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("box", false)]
    [Arguments("box", true)]
    [Arguments("unequal", false)]
    [Arguments("unequal", true)]
    public async Task Should_stitch_the_planar_setback_and_match_the_pinned_closed_solid(string model, bool moved)
    {
        var native = await SolidCoreReference.ReadObservations("setback_solid", "TEDTOOLKIT_SETBACK_SOLID_REFERENCE");
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var selected = SelectBoxCornerEdges(source, model == "box" ? [2, 2, 2] : [1.25, 2, 1.75], out var corner);
        var placement = moved ? Transform3d.Identity.Rotate(new(1, 2, -1), .65).Translate(new(20, -30, 17)) : Transform3d.Identity;
        if (moved)
        {
            source = source.Transform(placement);
            Array.Reverse(selected);
        }
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, selected, 6, out var inserted)).IsTrue();
        await Assert.That(source.Faces.Length).IsEqualTo(6);
        await Assert.That(source.Vertices.Length).IsEqualTo(8);

        var record = BrepConverter.ToRecordWithRadialUses(inserted!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
        var expected = native[$"{model}-solid"];
        await Assert.That(solid.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(solid.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(solid.Faces.Length).IsEqualTo((int)expected[2]);
        var loopSizes = native[$"{model}-patch-loops"];
        for (var j = 0; j < loopSizes.Length; j++)
        {
            var face = solid.Faces[source.Faces.Length + j];
            await Assert.That(face.Loops.Length).IsEqualTo(1);
            var uses = solid.GetLoop(face.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo((int)loopSizes[j]);
            foreach (var use in uses)
                await Assert.That(solid.GetRadialEdgeUses(use.Edge).Length).IsEqualTo(2);
        }
        await CheckPatchCorners(solid, source.Faces.Length, native, model, placement);
        await CheckEveryTrimLift(solid);

        var measures = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[3]).Within(2e-6);
        await Assert.That(measures.Volume).IsEqualTo(expected[4]).Within(2e-6);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.035)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_an_incomplete_corner_or_a_setback_outside_the_retained_edges()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var selected = SelectBoxCornerEdges(source, [2, 2, 2], out var corner);
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, selected.AsSpan(1), 6, out var invalid)).IsFalse();
        await Assert.That(invalid).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, selected, .5, out invalid)).IsFalse();
        await Assert.That(invalid).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, selected, 16, out invalid)).IsFalse();
        await Assert.That(invalid).IsNull();
    }

    private static async Task CheckEveryTrimLift(Brep solid)
    {
        foreach (var face in solid.Faces.ToArray())
        foreach (var loopId in face.Loops.ToArray())
        foreach (var use in solid.GetLoop(loopId).Edges.ToArray())
        {
            var curve = use.ParameterCurve;
            var edge = solid.GetEdge(use.Edge);
            for (var k = 0; k <= 8; k++)
            {
                var t = k / 8d;
                var uv = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, t));
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(t));
                await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(2e-8);
            }
        }
    }

    private static async Task CheckPatchCorners(Brep body, int firstPatch, IReadOnlyDictionary<string, double[]> native,
        string model, Transform3d placement)
    {
        var remaining = new List<Point3d[]>();
        for (var i = 0; i < 3; i++)
        {
            var patch = body.Faces[firstPatch + i].Surface;
            remaining.Add([patch.Evaluate(0, 0), patch.Evaluate(0, 1), patch.Evaluate(1, 0), patch.Evaluate(1, 1)]);
        }
        for (var i = 0; i < 3; i++)
        {
            var values = native[$"{model}-patch-{i}-corners"];
            var points = Enumerable.Range(0, 4).Select(j => placement.Transform(Vector(values, 3 * j).AsPoint())).ToArray();
            var candidates = remaining.Where(patch => points.All(p => patch.Any(q => p.OffsetFrom(q).Length < 4e-8))).ToArray();
            await Assert.That(candidates.Length).IsEqualTo(1);
            remaining.Remove(candidates[0]);
        }
    }
}
