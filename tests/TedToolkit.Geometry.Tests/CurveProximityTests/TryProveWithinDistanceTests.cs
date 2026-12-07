namespace TedToolkit.Geometry.Tests;

internal sealed class TryProveWithinDistanceTests
{
    private static readonly ParameterInterval Unit = new(0, 1);

    /// <summary>Compares each directed proof to Rust on either side of the sagitta, with and without endpoint balls.</summary>
    [Test]
    public async Task Should_prove_coverage_by_the_curve_or_end_balls()
    {
        var circle = new Circle3d(Frame3d.Identity, 4);
        var half = Math.Asin(.1 / 4);
        var height = 4 * Math.Cos(half);
        var left = new Point3d(-.1, height, 0);
        var right = new Point3d(.1, height, 0);
        var chord = new LineSegment3d(left, right);
        var arc = new ParameterInterval(Math.PI / 2 - half, Math.PI / 2 + half);
        var sagitta = 4 - height;
        bool[] decisions =
        [
            CurveProximity.TryProveWithinDistance(chord, Unit, circle, arc, sagitta * 1.001),
            CurveProximity.TryProveWithinDistance(circle, arc, chord, Unit, sagitta * 1.001),
            CurveProximity.TryProveWithinDistance(chord, Unit, circle, arc, sagitta * .999),
            CurveProximity.TryProveWithinDistance(circle, arc, chord, Unit, sagitta * .999),
            CurveProximity.TryProveWithinDistance(chord, Unit, circle, arc, sagitta * .5, [new(left, .11), new(right, .11)]),
            CurveProximity.TryProveWithinDistance(chord, Unit, circle, arc, sagitta * .5, [new(left, .04), new(right, .04)]),
        ];
        var expected = (await CurvatureSampleReference.Read())["overlap-directed"];
        await Assert.That(decisions.SequenceEqual(expected.Select(value => value == 1))).IsTrue();
    }

    /// <summary>Shows that a short line has a certificate in one direction and the reverse has no certificate.</summary>
    [Test]
    public async Task Should_distinguish_directed_and_mutual_coverage()
    {
        var shortLine = new LineSegment3d(new(2, 0, 0), new(8, 0, 0));
        var longLine = new LineSegment3d(default, new(10, 0, 0));
        var forward = CurveProximity.TryProveWithinDistance(shortLine, Unit, longLine, Unit, .01);
        var back = CurveProximity.TryProveWithinDistance(longLine, Unit, shortLine, Unit, .01);
        var expected = (await CurvatureSampleReference.Read())["overlap-asymmetric"];
        await Assert.That(forward).IsEqualTo(expected[0] == 1);
        await Assert.That(back).IsEqualTo(expected[1] == 1);
        await Assert.That(forward && back).IsEqualTo(expected[2] == 1);
    }

    /// <summary>Checks a trim that touches a discontinuity and one that lies wholly within a connected portion.</summary>
    [Test]
    public async Task Should_check_continuity_at_trim_boundaries()
    {
        var line = new LineSegment3d(default, new(1, 0, 0));
        var broken = new HomogeneousBSplineCurve(1,
            [new(default, 1), new(new(.1, 0, 0), 1), new(new(.9, 0, 0), 1), new(new(1, 0, 0), 1)], [0, 0, .5, .5, 1, 1]);
        await Assert.That(CurveProximity.TryProveWithinDistance(broken, new(0, .5), line, new(0, .1), .01)).IsFalse();
        await Assert.That(CurveProximity.TryProveWithinDistance(broken, new(0, .25), line, new(0, .05), .01)).IsTrue();
    }
}
