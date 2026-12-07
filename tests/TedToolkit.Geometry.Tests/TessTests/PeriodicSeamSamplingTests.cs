using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PeriodicSeamSamplingTests
{
    [Test]
    [Arguments("cylinder")]
    [Arguments("swapped")]
    [Arguments("split-hole")]
    [Arguments("lifted-hole")]
    [Arguments("curved-meridian")]
    [Arguments("node-cap")]
    [Arguments("two-turns")]
    public async Task Should_match_the_native_winding_and_seam_stations(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("periodic_seam_sampling", "TEDTOOLKIT_PERIODIC_SEAM_SAMPLING_REFERENCE");
        var row = observations[name];
        var index = 0;
        var swap = ReadInt() == 0;
        var curved = ReadInt() == 1;
        var period = Next();
        var chord = Next();
        var length = Next();
        var angle = Next();
        var periodic = swap ? new PeriodicFaceChart(period, 0) : new(0, period);
        var loops = ReadInt();
        var multiple = false;
        for (var i = 0; i < loops; i++)
        {
            var first = new Point2d(Next(), Next());
            var last = new Point2d(Next(), Next());
            var expectedWinding = Next();
            // When a trim endpoint names a different chart position, winding comes from the sampled path.
            var end = swap ? first with { X = first.X + .125 * period } : first with { Y = first.Y + .125 * period };
            var drift = periodic.Winding(first, last, end);
            var actual = swap ? drift.X : drift.Y;
            await Assert.That(actual).IsEqualTo(expectedWinding).Within(2e-14);
            multiple |= Math.Abs(actual) > period;
        }

        var cut = Next();
        if (cut < 0)
        {
            await Assert.That(multiple).IsTrue();
            await Assert.That(index).IsEqualTo(row.Length);
            return;
        }

        ICurve3d profile = curved
            ? new BSplineCurve(2, [new(3, 0, 0), new(4.3, 0, 3), new(2.3, 0, 7)], [0, 0, 0, 1, 1, 1])
            : new LineSegment3d(new(3, 0, 0), new(3, 0, 9));
        var surface = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1),
            Transform3d.Identity, profileParameterFirst: !swap);
        var tolerance = new MeshTolerance(chord, angle > 0 ? angle : null);
        var spans = ReadInt();
        for (var i = 0; i < spans; i++)
        {
            var min = Next();
            var max = Next();
            var count = ReadInt();
            var actual = PeriodicSeamSampling.Interior(min, max, (a, _, b) =>
                SurfaceGridSubdivision.IsSegmentFine(surface, At(a), At(b), tolerance, length));
            await Assert.That(actual.Length).IsEqualTo(count);
            if (count > 256)
            {
                await Assert.That(actual[0]).IsEqualTo(Next());
                await Assert.That(actual[count / 2]).IsEqualTo(Next());
                await Assert.That(actual[^1]).IsEqualTo(Next());
            }
            else
                foreach (var parameter in actual)
                    await Assert.That(parameter).IsEqualTo(Next()).Within(2e-14);

            var previous = min;
            foreach (var parameter in actual)
            {
                await Assert.That(parameter > previous && parameter < max).IsTrue();
                previous = parameter;
            }
        }
        await Assert.That(index).IsEqualTo(row.Length);

        Point2d At(double y) => swap ? new(cut, y) : new(y, cut);
        int ReadInt() => (int)Next();
        double Next() => row[index++];
    }
}
