using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("falling")]
    [Arguments("rising")]
    [Arguments("both")]
    [Arguments("swapped")]
    [Arguments("polynomial")]
    [Arguments("empty")]
    public async Task Should_match_the_exact_eased_round_from_solidcore(string name)
    {
        var native = await ReadEaseFixture();
        var from = ReadEaseSurface(native[$"{name}-source"]);
        var to = ReadEaseSurface(native[$"{name}-target"]);
        var expected = ReadEaseSurface(native[$"{name}-result"]);
        RoundEaseRamp[] ramps = name switch
        {
            "falling" or "swapped" => [new(10, 6)],
            "rising" => [new(8, 14)],
            "both" => [new(8, 6), new(13, 16)],
            "polynomial" => [new(9, 14)],
            _ => [],
        };
        var along = name == "swapped" ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var actual = ExactRoundBuilder.CreateEasedRound(from, to, along, ramps);
        await Assert.That(actual.DegreeU).IsEqualTo(expected.DegreeU);
        await Assert.That(actual.DegreeV).IsEqualTo(expected.DegreeV);
        await CompareEaseKnots(actual.KnotsU.ToArray(), expected.KnotsU.ToArray());
        await CompareEaseKnots(actual.KnotsV.ToArray(), expected.KnotsV.ToArray());
        await Assert.That(actual.Weights.Length).IsEqualTo(expected.Weights.Length);
        await Assert.That(actual.ControlPoints.Length).IsEqualTo(expected.ControlPoints.Length);
        for (var i = 0; i < actual.ControlPoints.Length; i++)
        {
            await Assert.That(actual.ControlPoints[i].OffsetFrom(expected.ControlPoints[i]).Length).IsLessThan(5e-12);
            if (!actual.Weights.IsEmpty)
                await Assert.That(actual.Weights[i]).IsEqualTo(expected.Weights[i]).Within(1e-13);
        }

        if (along == SurfaceParameterAxis.V)
        {
            from = from.SwapUV();
            to = to.SwapUV().ReverseV().Reparameterize(from.ActiveSurfaceBounds);
            actual = actual.SwapUV();
            expected = expected.SwapUV();
        }
        foreach (var u in new[] { 6d, 7, 8, 9, 10, 11.25, 12, 13, 14, 15, 16 })
        {
            await CompareEaseJets(actual.EvaluateJet(u, .41), expected.EvaluateJet(u, .41));
            await Assert.That(actual.Evaluate(u, 0).OffsetFrom(from.Evaluate(u, 0)).Length).IsLessThan(2e-12);
            await Assert.That(actual.Evaluate(u, 1).OffsetFrom(from.Evaluate(u, 1)).Length).IsLessThan(2e-12);
        }
        foreach (var ramp in ramps)
        {
            await CompareEaseJets(actual.EvaluateJet(ramp.From, .41, SplineKnotSide.Left), from.EvaluateJet(ramp.From, .41));
            await CompareEaseJets(actual.EvaluateJet(ramp.From, .41), from.EvaluateJet(ramp.From, .41));
            await CompareEaseJets(actual.EvaluateJet(ramp.To, .41, SplineKnotSide.Left), to.EvaluateJet(ramp.To, .41));
            await CompareEaseJets(actual.EvaluateJet(ramp.To, .41), to.EvaluateJet(ramp.To, .41));
        }
    }

    [Test]
    [Arguments("outside")]
    [Arguments("overlap")]
    [Arguments("full-weight-conflict")]
    [Arguments("domain-mismatch")]
    public async Task Should_refuse_incompatible_ease_requests_like_solidcore(string name)
    {
        var native = await ReadEaseFixture();
        var from = ReadEaseSurface(native["falling-source"]);
        var to = ReadEaseSurface(native["falling-target"]);
        RoundEaseRamp[] ramps = name switch
        {
            "outside" => [new(11, 5)],
            "overlap" => [new(7, 11), new(9, 15)],
            "full-weight-conflict" => [new(7, 11), new(12, 15)],
            _ => [new(11, 6)],
        };
        if (name == "domain-mismatch")
            to = to.Reparameterize(new(6, 0, 17, 1));
        await Assert.That(native[name][0]).IsEqualTo(0d);
        if (name == "outside")
        {
            await Assert.That(() => ExactRoundBuilder.CreateEasedRound(from, to, SurfaceParameterAxis.U, ramps))
                .Throws<ArgumentOutOfRangeException>();
            await Assert.That(() => ExactRoundBuilder.TryCreateEasedRoundWithRefusal(from, to, SurfaceParameterAxis.U,
                    ramps, out _, out _))
                .Throws<ArgumentOutOfRangeException>();
            return;
        }

        await Assert.That(() => ExactRoundBuilder.CreateEasedRound(from, to, SurfaceParameterAxis.U, ramps))
            .Throws<ArgumentException>();
        if (name == "domain-mismatch")
        {
            await Assert.That(() => ExactRoundBuilder.TryCreateEasedRoundWithRefusal(from, to, SurfaceParameterAxis.U,
                    ramps, out _, out _))
                .Throws<ArgumentException>();
            return;
        }

        // SolidCore's ease_law_on_span reports RampsOverlap for either source of conflicting weights.
        var expected = name == "overlap"
            ? new RoundEaseRampOverlap(new(9, 11), IncludesFullTargetWeight: false)
            : new RoundEaseRampOverlap(new(12, 15), IncludesFullTargetWeight: true);
        var accepted = ExactRoundBuilder.TryCreateEasedRoundWithRefusal(from, to, SurfaceParameterAxis.U, ramps,
            out var eased, out var overlap);
        await Assert.That(accepted).IsFalse();
        await Assert.That(eased).IsNull();
        await Assert.That(overlap).IsEqualTo(expected);

        var swapped = ExactRoundBuilder.TryCreateEasedRoundWithRefusal(from.SwapUV(), to.SwapUV(), SurfaceParameterAxis.V,
            ramps, out var swappedEase, out var swappedOverlap);
        await Assert.That(swapped).IsFalse();
        await Assert.That(swappedEase).IsNull();
        await Assert.That(swappedOverlap).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_insert_a_closed_eased_planar_setback_like_solidcore()
    {
        var native = await SolidCoreReference.ReadObservations("setback_eased_solid", "TEDTOOLKIT_SETBACK_EASED_SOLID_REFERENCE");
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var rounds = SelectBoxCornerEdges(source, [2, 2, 2], out var corner);
        await Assert.That(ExactRoundBuilder.TryInsertPlanarEasedSetback(source, corner, rounds, 6, 4, out var body)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(body!);
        var json = JsonSerializer.Serialize(record);
        var reloaded = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(reloaded))).IsEqualTo(json);
        await Assert.That(reloaded.IsManifoldSolid).IsTrue();
        var expected = native["eased-solid"];
        await Assert.That(reloaded.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(reloaded.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(reloaded.Faces.Length).IsEqualTo((int)expected[2]);
        await CheckPatchCorners(reloaded, source.Faces.Length, native, "eased", Transform3d.Identity);
        await CheckEveryTrimLift(reloaded);

        var definition = ((SetbackCornerFaceLabel)reloaded.Faces[source.Faces.Length].SurfaceLabel!).Fill;
        await Assert.That(definition.Order).IsEqualTo(2);
        var nativeRounds = Enumerable.Range(0, 3).Select(i =>
        {
            var settings = native[$"eased-round-{i}-settings"];
            var form = ReadEaseSurface(native[$"eased-round-{i}"]);
            return (Surface: settings[0] == 1 ? form : form.SwapUV(), End: settings[1]);
        }).ToArray();
        foreach (var round in definition.Rounds)
        {
            var near = Math.Abs(CrossCurvature(round.Surface, round.End));
            var atEaseStart = Math.Abs(CrossCurvature(round.Surface, round.End + 4));
            var middle = Math.Abs(CrossCurvature(round.Surface, round.End + 2));
            await Assert.That(near).IsLessThan(1e-10);
            await Assert.That(atEaseStart).IsEqualTo(.5).Within(1e-9);
            await Assert.That(middle).IsGreaterThan(near);
            await Assert.That(middle).IsLessThan(atEaseStart);

            var center = round.Surface.Evaluate(round.End, .5);
            var (reference, start) = nativeRounds.Single(candidate =>
                candidate.Surface.Evaluate(candidate.End, .5).OffsetFrom(center).Length < 1e-8);
            var length = round.Surface.DomainU.End - round.End;
            var end = reference.CreateIsoCurveAtV(0).FindParameterAtArcLength(start, length).Parameter;
            if (reference.Evaluate(start, 0).OffsetFrom(round.Surface.Evaluate(round.End, 0)).Length > 1e-8)
                reference = reference.ReverseV();
            var clipped = reference.Extract(new(new(start, end), reference.ActiveSurfaceBounds.V))
                .Reparameterize(round.Surface.ActiveSurfaceBounds);
            foreach (var u in new[] { 0d, 1, 2, 3, 4, 7, 10 })
            foreach (var v in new[] { 0d, .3, .62, 1 })
                await CompareEaseJets(round.Surface.EvaluateJet(u, v), clipped.EvaluateJet(u, v));
        }
        var nativePatches = Enumerable.Range(0, 6).Select(i => ReadEaseSurface(native[$"eased-fill-{i}"])).ToArray();
        foreach (var surface in reloaded.Faces.ToArray().Skip(source.Faces.Length).Take(6).Select(face => face.Surface))
            await Assert.That(nativePatches.Count(patch => surface.CertifyCornerNet(patch, definition.Tolerance))).IsEqualTo(1);

        const double integrationAccuracy = 1e-8;
        var measures = BrepOperations.Measure(record, integrationAccuracy);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[3]).Within(integrationAccuracy * expected[3]);
        await Assert.That(measures.Volume).IsEqualTo(expected[4]).Within(3e-6);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.035)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);

        static double CrossCurvature(BSplineSurface surface, double station)
        {
            var jet = surface.EvaluateJet(station, 0);
            if (!jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var normal))
                throw new InvalidOperationException("The eased rail has no tangent plane.");
            return jet.DerivativeVV.Dot(normal) / jet.DerivativeV.LengthSquared;
        }
    }

    [Test]
    public async Task Should_refuse_an_ease_that_consumes_the_remaining_guide()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var rounds = SelectBoxCornerEdges(source, [2, 2, 2], out var corner);
        await Assert.That(ExactRoundBuilder.TryInsertPlanarEasedSetback(source, corner, rounds, 6, 10, out var body)).IsFalse();
        await Assert.That(body).IsNull();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadEaseFixture() =>
        SolidCoreReference.ReadObservations("setback_ease", "TEDTOOLKIT_SETBACK_EASE_REFERENCE");

    private static BSplineSurface ReadEaseSurface(double[] row) =>
        (BSplineSurface)SurfaceConverter.ToKernel(ReadSplineRecord(row));

    private static async Task CompareEaseKnots(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-13);
    }

    private static async Task CompareEaseJets(SurfaceDerivatives3d actual, SurfaceDerivatives3d expected)
    {
        await Assert.That(actual.Position.OffsetFrom(expected.Position).Length).IsLessThan(3e-11);
        await Assert.That(actual.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThan(3e-10);
        await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeV).Length).IsLessThan(3e-10);
        await Assert.That(actual.DerivativeUU.Subtract(expected.DerivativeUU).Length).IsLessThan(1e-9);
        await Assert.That(actual.DerivativeUV.Subtract(expected.DerivativeUV).Length).IsLessThan(1e-9);
        await Assert.That(actual.DerivativeVV.Subtract(expected.DerivativeVV).Length).IsLessThan(1e-9);
    }
}
