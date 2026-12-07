namespace TedToolkit.Geometry.Tests;

internal static class SeamContinuityReference
{
    internal static LineSegment3d Line => new(new(0, .2, 0), new(0, .8, 0));

    internal static BSplineSurface Graph(ReadOnlySpan<double> height)
    {
        var controls = new Point3d[10];
        for (var i = 0; i < height.Length; i++)
        {
            controls[2 * i] = new(i / 4d, 0, height[i]);
            controls[2 * i + 1] = new(i / 4d, 1, height[i]);
        }
        return new(4, 1, controls, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [0, 0, 1, 1]);
    }

    internal static BrepFace GraphFace() => new(Graph([0, 0, 1d / 12, 7d / 24, .75]), []);

    internal static BrepFace PlaneFace(bool tilted = false)
    {
        var plane = tilted ? new PlanarSurface3d(new(0, 0, .1), new(Math.Cos(.3), 0, Math.Sin(.3)), new(0, 1, 0))
            : new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        return new(plane, new(-1, 0, 1, 1), []);
    }

    internal static Brep EdgeBody() => new([], [new(Line, new(.1, .9), null, null)], [], [PlaneFace(), GraphFace()], [], []);

    internal static async Task CheckMeasure(string name, SeamContinuityMeasure? measure)
    {
        var expected = (await CurvatureSampleReference.Read())[$"seam-{name}"];
        if (expected[0] == 0)
        {
            await Assert.That(measure).IsNull();
            return;
        }
        await Assert.That(measure).IsNotNull();
        await CheckValues(measure!.Value, expected[1..]);
    }

    internal static async Task CheckStations(string name, SeamContinuityStation[] stations)
    {
        var expected = (await CurvatureSampleReference.Read())[$"seam-{name}"];
        await Assert.That(stations.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < stations.Length; i++)
        {
            var offset = 1 + 19 * i;
            await Assert.That(stations[i].Fraction).IsEqualTo(expected[offset]).Within(1e-14);
            await CheckValues(stations[i].Measure, expected[(offset + 1)..(offset + 19)]);
        }
    }

    private static async Task CheckValues(SeamContinuityMeasure m, double[] expected)
    {
        double[] values =
        [
            m.Point.X, m.Point.Y, m.Point.Z, m.FirstFoot.Point.X, m.FirstFoot.Point.Y, m.FirstFoot.Point.Z,
            m.SecondFoot.Point.X, m.SecondFoot.Point.Y, m.SecondFoot.Point.Z,
            m.FirstFoot.SurfaceParameters.X, m.FirstFoot.SurfaceParameters.Y, m.SecondFoot.SurfaceParameters.X, m.SecondFoot.SurfaceParameters.Y,
            m.Gap, m.NormalAngleRadians, m.CurvatureJump, m.CurvatureChangeJump, m.CurvatureChangeRateJump,
        ];
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i]).IsEqualTo(expected[i]).Within(i == 14 ? 5e-8 : 2e-9).Because($"measurement component {i}");
    }
}
