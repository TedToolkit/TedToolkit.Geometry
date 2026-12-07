using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class MeshToleranceTests
{
    private static readonly SplineCurveRecord Arc = new(2, [new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)],
        [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);

    [Test]
    public async Task Should_match_the_display_and_export_size_presets_and_keep_bitwise_keys()
    {
        var reference = await CurvatureSampleReference.Read();
        double[] sizes = [0, 3, 10, 20000, -1, double.NaN];
        var values = sizes.SelectMany(size =>
        {
            var display = MeshTolerance.ForDisplaySize(size);
            var export = MeshTolerance.ForExportSize(size);
            return new[] { display.Chord, display.FacetAngleRadians.GetValueOrDefault(), export.Chord, export.FacetAngleRadians.GetValueOrDefault() };
        }).ToArray();
        await SurfaceControlNetEditTests.CheckValues(values, reference["mesh-tolerance-presets"], 1e-14);
        await Assert.That(MeshTolerance.ForExportSize(10).FacetAngleRadians).IsNull();
        await Assert.That(MeshTolerance.ForDisplay(.2)).IsEqualTo(new MeshTolerance(.2, Math.PI / 9));
        var negativeZero = BitConverter.UInt64BitsToDouble(0x8000000000000000);
        var absent = new MeshTolerance(negativeZero);
        var first = absent with { FacetAngleRadians = BitConverter.UInt64BitsToDouble(0x7ff8000000000001) };
        var second = absent with { FacetAngleRadians = BitConverter.UInt64BitsToDouble(0x7ff8000000000002) };
        await SurfaceControlNetEditTests.CheckValues([absent.GetBitwiseKey() != default(MeshTolerance).GetBitwiseKey() ? 1 : 0,
            first.GetBitwiseKey() != absent.GetBitwiseKey() ? 1 : 0, first.GetBitwiseKey() != second.GetBitwiseKey() ? 1 : 0],
            reference["mesh-tolerance-keys"], 0);
        await Assert.That(first.ToOptions(double.NaN).ChordTolerance).IsEqualTo(.05);
        await Assert.That(() => first.ToOptions(double.PositiveInfinity)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_apply_the_native_size_floor_to_a_body_edge()
    {
        var start = Arc.Controls[0];
        var end = Arc.Controls[^1];
        var record = new BrepRecord(BrepRecord.CurrentVersion, [new(start, null), new(end, null)],
            [new(Arc, 0, 1, 0, 1, false, null)], [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
        var options = new MeshTolerance(1e-10).ToOptions(20000);
        var mesh = BrepTessellator.TessellateAll(record, options);
        var points = mesh.EdgeVertices[0].Select(index => mesh.Vertices[index]).SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray();
        await SurfaceControlNetEditTests.CheckValues(points, (await CurvatureSampleReference.Read())["mesh-tolerance-size-floor"], 1e-11);
        await Assert.That(options.ChordTolerance).IsEqualTo(.02).Within(1e-15);
        await Assert.That(mesh.EdgeSamplingLimits.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments("invalid", double.NaN, double.PositiveInfinity)]
    [Arguments("angle-floor", 1d, 1e-12)]
    public async Task Should_match_the_native_curve_after_tolerance_normalization(string key, double chord, double angle)
    {
        var samples = CurveTessellator.Sample(Arc, 0, 1, chord, angle);
        var points = samples.Points.SelectMany(p => new[] { p.X, p.Y, p.Z }).ToArray();
        await SurfaceControlNetEditTests.CheckValues(points, (await CurvatureSampleReference.Read())[$"mesh-tolerance-{key}"], 1e-11);
        await Assert.That(samples.Limit).IsEqualTo(EdgeSamplingLimitReason.None);
    }
}
