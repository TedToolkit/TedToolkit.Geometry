using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("equal-area", false)]
    [Arguments("fixed-weight", true)]
    [Arguments("automatic", false)]
    public async Task Should_insert_a_g2_setback_and_match_the_pinned_closed_solid(string name, bool moved)
    {
        var native = await SolidCoreReference.ReadObservations("setback_g2_solid", "TEDTOOLKIT_SETBACK_G2_SOLID_REFERENCE");
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var selected = SelectBoxCornerEdges(source, name == "equal-area" ? [2, 2, 2] : [1.25, 2, 1.75], out var corner);
        var placement = moved ? Transform3d.Identity.Rotate(new(1, 2, -1), .65).Translate(new(20, -30, 17)) : Transform3d.Identity;
        if (moved)
        {
            source = source.Transform(placement);
            Array.Reverse(selected);
        }

        Brep? inserted;
        var success = name == "automatic"
            ? ExactRoundBuilder.TryInsertPlanarG2Setback(source, corner, selected, out inserted)
            : ExactRoundBuilder.TryInsertPlanarG2Setback(source, corner, selected, 6, out inserted,
                thumbweight: name == "fixed-weight" ? 0d : null);
        await Assert.That(success).IsTrue();
        await Assert.That(source.Faces.Length).IsEqualTo(6);
        await Assert.That(source.Vertices.Length).IsEqualTo(8);

        var record = BrepConverter.ToRecordWithRadialUses(inserted!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var reloaded = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(reloaded))).IsEqualTo(json);
        await Assert.That(reloaded.IsManifoldSolid).IsTrue();
        await Assert.That(reloaded.GetMaterialCensus()).IsEqualTo((1, 0));

        var expected = native[$"{name}-solid"];
        await Assert.That(reloaded.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(reloaded.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(reloaded.Faces.Length).IsEqualTo((int)expected[2]);
        var loopSizes = native[$"{name}-patch-loops"];
        var start = source.Faces.Length;
        for (var i = 0; i < loopSizes.Length; i++)
        {
            var face = reloaded.Faces[start + i];
            var label = (SetbackCornerFaceLabel)face.SurfaceLabel!;
            await Assert.That(label.PatchIndex).IsEqualTo(i);
            await Assert.That(label.Fill.Order).IsEqualTo(2);
            await Assert.That(face.Loops.Length).IsEqualTo(1);
            var uses = reloaded.GetLoop(face.Loops[0]).Edges.ToArray();
            await Assert.That(uses.Length).IsEqualTo((int)loopSizes[i]);
            foreach (var use in uses)
                await Assert.That(reloaded.GetRadialEdgeUses(use.Edge).Length).IsEqualTo(2);
            if (i < selected.Length)
                await CheckG2SetbackContact(face.Surface, label.Fill);
        }

        await CheckPatchCorners(reloaded, start, native, name, placement);
        await CheckEveryTrimLift(reloaded);
        var measures = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[3]).Within(2e-6);
        await Assert.That(measures.Volume).IsEqualTo(expected[4]).Within(2e-6);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.035)));
        var expectedMesh = native[$"{name}-mesh"];
        await Assert.That(mesh.OpenEdges).IsEqualTo((int)expectedMesh[2]);
        await Assert.That(mesh.InvalidEdges).IsEqualTo((int)expectedMesh[3]);
        await Assert.That(mesh.Euler).IsEqualTo((int)expectedMesh[4]);
    }

    [Test]
    [Arguments(.5)]
    [Arguments(16)]
    public async Task Should_refuse_a_g2_setback_outside_the_available_interval(double setback)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var selected = SelectBoxCornerEdges(source, [2, 2, 2], out var corner);
        await Assert.That(ExactRoundBuilder.TryInsertPlanarG2Setback(source, corner, selected, setback, out var failed)).IsFalse();
        await Assert.That(failed).IsNull();
    }

    private static async Task CheckG2SetbackContact(BSplineSurface patch, SetbackFillDefinition3d fill)
    {
        var midpoint = patch.Evaluate(0, .5);
        var round = fill.Rounds.Single(round => round.Surface.Evaluate(round.End, .5).OffsetFrom(midpoint).Length < 1e-8);
        var reverse = round.Surface.Evaluate(round.End, 0).OffsetFrom(patch.Evaluate(0, 0)).Length > 1e-8;
        foreach (var t in new[] { .2, .5, .8 })
        {
            var outer = patch.EvaluateJet(0, t);
            var retained = round.Surface.EvaluateJet(round.End, reverse ? 1 - t : t);
            var normal = UnitNormal(outer);
            await Assert.That(outer.Position.OffsetFrom(retained.Position).Length).IsLessThan(1e-8);
            await Assert.That(Math.Abs(normal.Dot(UnitNormal(retained)))).IsEqualTo(1d).Within(1e-10);
            await Assert.That(NormalCurvature(outer.DerivativeV, outer.DerivativeVV, normal))
                .IsEqualTo(NormalCurvature(retained.DerivativeV, retained.DerivativeVV, normal)).Within(1e-8);
            await Assert.That(Math.Abs(NormalCurvature(outer.DerivativeU, outer.DerivativeUU, normal))).IsLessThan(1e-8);
            await Assert.That(Math.Abs(outer.DerivativeUV.Dot(normal))).IsLessThan(1e-8);

            foreach (var edge in new[] { 0d, 1d })
            {
                var seam = patch.EvaluateJet(t, edge);
                var side = UnitNormal(seam);
                await Assert.That(Math.Abs(NormalCurvature(seam.DerivativeU, seam.DerivativeUU, side))).IsLessThan(1e-8);
                await Assert.That(Math.Abs(NormalCurvature(seam.DerivativeV, seam.DerivativeVV, side))).IsLessThan(1e-8);
                await Assert.That(Math.Abs(seam.DerivativeUV.Dot(side))).IsLessThan(1e-8);
            }
        }

        static double NormalCurvature(Vector3d derivative, Vector3d second, Vector3d normal) =>
            second.Dot(normal) / derivative.LengthSquared;

        static Vector3d UnitNormal(SurfaceDerivatives3d jet)
        {
            if (!jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var normal))
                throw new InvalidOperationException("The stitched surface has an undefined tangent plane.");
            return normal;
        }
    }
}
