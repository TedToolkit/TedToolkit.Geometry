namespace TedToolkit.Geometry.Tests;

internal sealed class CoonsFaceTwistTests
{
    [Test]
    [Arguments("mean", false, false, false, false)]
    [Arguments("left-and-right", true, true, false, false)]
    [Arguments("bottom-and-top", false, false, true, true)]
    [Arguments("left-only", true, false, false, false)]
    [Arguments("left-and-top", true, false, false, true)]
    [Arguments("all-faces", true, true, true, true)]
    public async Task Should_match_the_native_face_side_corner_twists(string name, bool left, bool right, bool bottom, bool top)
    {
        var rows = await SolidCoreReference.ReadObservations("coons_face_twists", "TEDTOOLKIT_COONS_FACE_TWISTS_REFERENCE");
        var expected = rows[name];
        var patch = MakePatch(left, right, bottom, top, CoonsDerivativeCompatibility.AdjustEndpointMagnitudes);
        (double U, double V)[] sites = [(0, .25), (1, .75), (.25, 0), (.75, 1), (.23, .67), (0, .75),
            (1, .25), (.75, 0), (.25, 1), (0, 0), (0, 1), (1, 0), (1, 1)];
        var partials = new Vector3d[3];
        var index = 0;
        foreach (var (u, v) in sites)
        {
            var value = patch.EvaluateDerivatives(u, v, 1, 1, partials);
            await Check(value.OffsetFrom(default));
            await Check(partials[1]);
            await Check(partials[0]);
            await Check(partials[2]);

            if (u is 0 or 1 || v is 0 or 1)
                await Assert.That(value.OffsetFrom(new(u, v, 0)).Length).IsLessThanOrEqualTo(2e-13);
        }
        await Assert.That(index).IsEqualTo(expected.Length);

        var leftMiss = Math.Abs(patch.EvaluateWithDerivatives(0, .25).DerivativeU.Z);
        if (name is "left-and-right" or "left-only")
            await Assert.That(leftMiss).IsLessThanOrEqualTo(1e-12);
        if (name is "mean" or "all-faces" or "bottom-and-top")
            await Assert.That(leftMiss).IsGreaterThan(.04);

        async Task Check(Vector3d actual)
        {
            var target = new Vector3d(expected[index], expected[index + 1], expected[index + 2]);
            index += 3;
            await Assert.That(actual.Subtract(target).Length).IsLessThanOrEqualTo(2e-12);
        }
    }

    [Test]
    public async Task Should_keep_strict_twist_compatibility_when_a_face_side_is_marked()
    {
        await Assert.That(() => MakePatch(true, true, false, false, CoonsDerivativeCompatibility.Strict))
            .Throws<ArgumentException>();
    }

    private static BSplineSurface MakePatch(bool left, bool right, bool bottom, bool top,
        CoonsDerivativeCompatibility compatibility)
    {
        const double third = 1d / 3;
        var plane = Bezier(new(1, 0, 0), new(1, 0, 0), new(1, 0, 0), new(1, 0, 0));
        var blend = Bezier(new(0, 1, 0), new(0, 1, third), new(0, 1, third), new(0, 1, 0));
        return BSplineSurface.CreateCoonsPatch(
            new(Along(default, new(1, 0, 0)), blend) { IsFaceSide = bottom },
            new(Along(new(0, 1, 0), new(1, 0, 0)), blend) { IsFaceSide = top },
            new(Along(default, new(0, 1, 0)), plane) { IsFaceSide = left },
            new(Along(new(1, 0, 0), new(0, 1, 0)), plane) { IsFaceSide = right },
            new(compatibility, UseUnitInterval: true, ModelTolerance: 1e-6));

        static BSplineCurve Along(Point3d start, Vector3d delta) =>
            Bezier(start, start.Along(delta, third), start.Along(delta, 2 * third), start.Along(delta, 1));
    }

    private static BSplineCurve Bezier(Point3d a, Point3d b, Point3d c, Point3d d) =>
        new(3, [a, b, c, d], [0, 0, 0, 0, 1, 1, 1, 1]);
}
