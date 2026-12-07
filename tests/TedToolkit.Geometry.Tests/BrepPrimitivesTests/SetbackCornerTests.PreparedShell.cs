using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("d-prism")]
    [Arguments("knife-edge")]
    public async Task Should_close_the_prepared_curved_setback_shell_and_match_the_native_solid(string name)
    {
        var (opening, native) = await SolidCoreReference.ReadRecord("setback_curved_boundary",
            "TEDTOOLKIT_SETBACK_CURVED_BOUNDARY_REFERENCE", $"{name}-prepared");
        var kept = BrepConverter.ToKernel(SolidCoreBrepReference.Read(opening), validateTopology: true);
        var (faces, rounds) = ReadCurvedGraphInputs(native, name, Transform3d.Identity);
        var tolerance = native[$"{name}-tolerance"][0];
        var definition = new SetbackFillDefinition3d([.. faces], [.. rounds], 1, tolerance, convex: true, containment: 0);
        await Assert.That(kept.IsManifoldSolid).IsFalse();
        await Assert.That(definition.TryClosePreparedShell(kept, out var closed)).IsTrue();
        await Assert.That(kept.IsManifoldSolid).IsFalse();

        var expected = native[$"{name}-closed"];
        await Assert.That(closed!.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(closed.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(closed.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(closed.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(closed.Faces.ToArray().Count(face => face.SurfaceLabel is SetbackCornerFaceLabel)).IsEqualTo(6);
        await CheckSeamLifts(closed, kept.Faces.Length, tolerance);

        var record = BrepConverter.ToRecordWithRadialUses(closed);
        var json = JsonSerializer.Serialize(record);
        var serialized = JsonSerializer.Deserialize<BrepRecord>(json)!;
        serialized.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(serialized, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var measures = BrepOperations.Measure(serialized, 1e-7);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[3]).Within(2e-4);
        await Assert.That(measures.Volume).IsEqualTo(expected[4]).Within(2e-4);

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(serialized, new BrepTessellationOptions(.045)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo((int)(expected[0] - expected[1] + expected[2]));

        var moved = kept.Transform(Transform3d.Identity.Translate(new(0, 0, 4 * tolerance)));
        await Assert.That(definition.TryClosePreparedShell(moved, out var refused)).IsFalse();
        await Assert.That(refused).IsNull();
    }

    private static async Task CheckSeamLifts(Brep body, int retainedCount, double tolerance)
    {
        var count = 0;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            if ((uses[0].Face.Index < retainedCount) == (uses[1].Face.Index < retainedCount))
                continue;
            count++;
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                var edge = body.GetEdge(id);
                for (var k = 0; k <= 8; k++)
                {
                    var t = k / 8d;
                    var uv = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, t));
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(t));
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length)
                        .IsLessThan(tolerance).Because($"retained seam {i}, face {use.Face.Index}, sample {k}");
                }
            }
        }
        await Assert.That(count).IsEqualTo(9);
    }
}
