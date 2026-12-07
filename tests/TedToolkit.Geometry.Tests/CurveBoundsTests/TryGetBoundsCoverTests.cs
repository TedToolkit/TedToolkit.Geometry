using TedToolkit.Geometry.Tests.CurveGapQueriesTests;

namespace TedToolkit.Geometry.Tests.CurveBoundsTests;

internal sealed class TryGetBoundsCoverTests
{
    /// <summary>Encloses every sampled point of each native conic, including the ellipse branch change.</summary>
    [Test]
    [Arguments(RationalConicKind.Ellipse, "conic-ellipse")]
    [Arguments(RationalConicKind.Hyperbola, "conic-hyperbola")]
    [Arguments(RationalConicKind.Parabola, "conic-parabola")]
    [Arguments(RationalConicKind.Line, "conic-line")]
    public async Task Should_cover_the_rotated_conic_on_each_piece(RationalConicKind kind, string name)
    {
        var native = (await StitchGapReference.Read())[name];
        ICurve3d conic = new RationalConic2d(kind, 2, .5, new(3, -1), .7);
        var range = new ParameterInterval(native[0], native[1]);
        await Assert.That(conic.TryGetBoundsCover(range, out var boxes, partsPerSpan: 37)).IsTrue();
        await Assert.That(boxes.Length).IsEqualTo((int)native[^1]);
        await Assert.That(conic.TryBoundDistanceToPoint(range, default, out var distance)).IsTrue();
        await Assert.That(distance).IsLessThanOrEqualTo(native[2] + 1e-10);
        for (var i = 0; i <= 16; i++)
        {
            var point = conic.Evaluate(range.Evaluate(i / 16d));
            var expected = new Point3d(native[3 + i * 2], native[4 + i * 2], 0);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-11);
            await Assert.That(point.OffsetFrom(default).Length).IsLessThanOrEqualTo(distance + 1e-12);
        }
        for (var i = 0; i < boxes.Length; i++)
        for (var j = 0; j <= 12; j++)
        {
            var t = range.Evaluate((i + j / 12d) / boxes.Length);
            await Assert.That(boxes[i].Contains(conic.Evaluate(t), 1e-11)).IsTrue();
        }
    }

    /// <summary>Splits a spline cover at all original knots before subdividing each span.</summary>
    [Test]
    public async Task Should_keep_the_spike_span_in_a_separate_box()
    {
        var expected = (await StitchGapReference.Read())["bump"];
        double[] stations = [0, 1d / 16, 1d / 8, 3d / 16, 1];
        var curve = new BSplineCurve(1, stations.Select((x, i) => new Point3d(x, i == 2 ? 1 : 0, 0)).ToArray(),
            [0, .. stations, 1]);
        var found = curve.TryGetBoundsCover(new(0, 1), out var boxes, partsPerSpan: 4);
        await Assert.That(found).IsTrue();
        await Assert.That(boxes.Length).IsEqualTo((int)expected[3]);
        await Assert.That(boxes[7].Contains(new(.125, 1, 0))).IsTrue();
        await Assert.That(boxes[15].Max.Y).IsEqualTo(0);
        await Assert.That(curve.TryGetBoundsCover(new(-.1, .8), out _)).IsFalse();
    }
}
