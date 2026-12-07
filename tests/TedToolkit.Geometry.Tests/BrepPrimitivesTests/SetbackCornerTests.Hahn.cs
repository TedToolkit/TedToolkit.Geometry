using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("eased", 2)]
    [Arguments("circular", 1)]
    [Arguments("recharted", 1)]
    public async Task Should_build_the_planar_g2_setback_like_solidcore(string name, int faceOrder)
    {
        var native = await ReadHahnFixture();
        var rounds = ReadHahnRounds(native, name);
        if (name == "recharted")
            rounds[2] = rounds[2] with { Surface = rounds[2].Surface.SwapUV(), Along = SurfaceParameterAxis.V };
        var boundary = SetbackHahnBoundary.Create(ReadBoxFaces(), rounds, faceOrder, 1e-9);
        var referenceCycle = native[$"{name}-cycle"];
        for (var i = 0; i < boundary.Cycle.Length; i++)
        {
            var side = boundary.Cycle[i];
            await Assert.That(side.RoundIndex).IsEqualTo((int)referenceCycle[1 + 3 * i]);
            await Assert.That(side.FaceIndex).IsEqualTo((int)referenceCycle[2 + 3 * i]);
            await Assert.That(side.Reversed).IsEqualTo(referenceCycle[3 + 3 * i] != 0);
        }

        var fill = SetbackHahnFill.Create(boundary, 1e-9);
        await Assert.That(fill).IsNotNull();
        await Assert.That(fill!.Degree).IsEqualTo((int)referenceCycle[0]);
        await Assert.That(fill.Patches.Length).IsEqualTo(6);
        for (var i = 0; i < fill.Patches.Length; i++)
        {
            var reference = ReadRound(native[$"{name}-patch-{i}"]);
            var patch = fill.Patches[i];
            foreach (var u in new[] { 0d, .25, .6, 1 })
            foreach (var v in new[] { 0d, .15, .5, .75, 1 })
            {
                var a = patch.EvaluateJet(u, v);
                var b = reference.EvaluateJet(u, v);
                await Assert.That(a.Position.OffsetFrom(b.Position).Length).IsLessThan(2e-11);
                await Assert.That(a.DerivativeU.Subtract(b.DerivativeU).Length).IsLessThan(1e-10);
                await Assert.That(a.DerivativeV.Subtract(b.DerivativeV).Length).IsLessThan(1e-10);
                await Assert.That(a.DerivativeUU.Subtract(b.DerivativeUU).Length).IsLessThan(1e-9);
                await Assert.That(a.DerivativeUV.Subtract(b.DerivativeUV).Length).IsLessThan(1e-9);
                await Assert.That(a.DerivativeVV.Subtract(b.DerivativeVV).Length).IsLessThan(1e-9);
            }
        }
    }

    [Test]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_normalize_the_circular_round_jet_independently_of_its_spline_chart(int order)
    {
        var native = await ReadHahnFixture();
        var canonical = ReadHahnRounds(native, "circular")[0];
        var recharted = ReadHahnRounds(native, "recharted")[0];
        var a = SetbackCorner.ReadGeometricSection(SetbackCorner.ReadEndSection(canonical, order), order);
        var b = SetbackCorner.ReadGeometricSection(SetbackCorner.ReadEndSection(recharted, order), order);
        var c = SetbackCorner.ReadEndSection(canonical, order);
        var d = SetbackCorner.ReadEndSection(recharted, order);
        await CompareRows(a.Position, b.Position);
        await CompareRows(a.First, b.First);
        await CompareRows(c.Position, d.Position);
        await CompareRows(c.First, d.First);
        if (order == 2)
        {
            await CompareRows(a.Second!, b.Second!);
            await CompareRows(c.Second!, d.Second!);
        }
        await Assert.That(a.Position.Evaluate(0).OffsetFrom(c.Position.Evaluate(0)).Length).IsLessThan(5e-14);
        await Assert.That(a.Position.Evaluate(1).OffsetFrom(c.Position.Evaluate(1)).Length).IsLessThan(5e-14);
    }

    [Test]
    [Arguments("noncircular", "eased", 1, "circular arc")]
    [Arguments("circular-g2-planes", "circular", 2, "requested continuity")]
    public async Task Should_refuse_incompatible_g2_rounds_like_solidcore(string refusal, string source, int faceOrder, string reason)
    {
        var native = await ReadHahnFixture();
        var rounds = ReadHahnRounds(native, source);
        await Assert.That(native[refusal][0]).IsEqualTo(0d);
        await Assert.That(() => SetbackHahnBoundary.Create(ReadBoxFaces(), rounds, faceOrder, 1e-9))
            .Throws<ArgumentException>().WithMessageMatching($"*{reason}*");
    }

    [Test]
    [Arguments(0, false)]
    [Arguments(3, true)]
    public async Task Should_rebuild_a_planar_g2_record_like_solidcore(int patchIndex, bool rechart)
    {
        var native = await ReadHahnFixture();
        var evidence = native["g2-record"];
        await Assert.That(evidence[patchIndex == 0 ? 1 : 2]).IsEqualTo(1d);
        var fill = ReadHahnRecord(native);
        var original = ReadRound(native[$"eased-patch-{patchIndex}"]);
        var authored = rechart ? original.SwapUV().ReverseV() : original;
        var record = new SetbackCornerSurfaceRecord(new(fill, patchIndex), (SplineSurfaceRecord)SurfaceConverter.ToRecord(authored));
        var json = JsonSerializer.Serialize<SurfaceRecord>(record);
        var read = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(read))).IsEqualTo(json);
        await Assert.That(read.EvaluateWithDerivatives(.37, .61)).IsEqualTo(authored.EvaluateWithDerivatives(.37, .61));
    }

    [Test]
    public async Task Should_refuse_a_g2_record_with_an_altered_control_like_solidcore()
    {
        var native = await ReadHahnFixture();
        await Assert.That(native["g2-record"][3]).IsEqualTo(0d);
        var form = ReadSplineRecord(native["eased-patch-0"]);
        var control = form.Controls[14];
        var changed = form with { Controls = form.Controls.SetItem(14, control with { X = control.X + .25 }) };
        var record = new SetbackCornerSurfaceRecord(new(ReadHahnRecord(native), 0), changed);
        await Assert.That(() => SurfaceConverter.ToKernel(record)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_certify_a_strict_normal_side_and_reject_a_fold()
    {
        static SetbackBezierNet MakeNet(double far)
        {
            Point3d[] points = [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(far, 0, 0), new(far, 1, 0)];
            return new(2, 1, Array.ConvertAll(points, point => HomogeneousPoint3d.FromCartesian(point)));
        }

        var regular = MakeNet(1);
        await Assert.That(SetbackPatchConvexity.CertifyNormalSide(regular, Axes[2])).IsEqualTo(1);
        await Assert.That(SetbackPatchConvexity.CertifyNormalSide(regular, Axes[2].Scale(-1))).IsEqualTo(-1);
        await Assert.That(SetbackPatchConvexity.CertifyNormalSide(regular, Axes[0])).IsEqualTo(0);
        await Assert.That(SetbackPatchConvexity.CertifyNormalSide(MakeNet(0), Axes[2])).IsEqualTo(0);
    }

    private static SetbackFillRecord ReadHahnRecord(IReadOnlyDictionary<string, double[]> rows) =>
        new([.. Axes.Select(axis => new SetbackPlaneRecord(default, new(-axis.X, -axis.Y, -axis.Z)))],
            [.. Enumerable.Range(0, 3).Select(i => new SetbackRoundRecord(ReadSplineRecord(rows[$"eased-input-{i}"]),
                AlongU: true, End: 6, CornerAbove: false))], 2, 1e-9, true, rows["g2-record"][0]);

    private static async Task CompareRows(HomogeneousBSplineCurve a, HomogeneousBSplineCurve b)
    {
        await Assert.That(a.Degree).IsEqualTo(b.Degree);
        for (var i = 0; i <= a.Degree; i++)
        {
            var x = a.ControlPoints[i];
            var y = b.ControlPoints[i];
            await Assert.That(x.Numerator.Subtract(y.Numerator).Length).IsLessThan(5e-12);
            await Assert.That(x.Weight).IsEqualTo(y.Weight).Within(5e-13);
        }
    }

    private static SetbackRound[] ReadHahnRounds(IReadOnlyDictionary<string, double[]> rows, string name) =>
        [.. Enumerable.Range(0, 3).Select(i =>
        {
            var top = name == "recharted" && i == 1;
            return new SetbackRound(ReadRound(rows[$"{name}-input-{i}"]), SurfaceParameterAxis.U, top ? 16 : 6, top);
        })];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadHahnFixture() =>
        SolidCoreReference.ReadObservations("setback_hahn", "TEDTOOLKIT_SETBACK_HAHN_REFERENCE");
}
