namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class ProjectionReconstructionTests
{
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    /// <summary>Matches the native trace in world coordinates and densely checks both original projections.</summary>
    [Test]
    [Arguments("cubic")]
    [Arguments("model-scale")]
    [Arguments("oblique")]
    public async Task Should_reconstruct_the_shared_part_of_both_projections(string scenario)
    {
        var reference = await Reference();
        var expected = reference[scenario];
        var tolerance = reference["tolerance"][0];
        var (first, a, second, b) = MakeCase(scenario);

        var curve = await Check(SurfaceIntersections.ReconstructFromProjections(first, a, second, b));
        if (scenario == "oblique")
            await Check(SurfaceIntersections.ReconstructFromProjections(second, b.Scale(-2), first, a.Scale(-3)));

        var errorA = 0d;
        var errorB = 0d;
        for (var i = 0; i <= 512; i++)
        {
            var point = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, i / 512d));
            var onA = AtX(first, point.X);
            var onB = AtX(second, point.X);
            errorA = Math.Max(errorA, point.OffsetFrom(onA).Cross(a).Length / a.Length);
            errorB = Math.Max(errorB, point.OffsetFrom(onB).Cross(b).Length / b.Length);
        }
        await Assert.That(errorA).IsLessThanOrEqualTo(2 * tolerance);
        await Assert.That(errorB).IsLessThanOrEqualTo(2 * tolerance);

        async Task<BSplineCurve> Check(BSplineCurve[] curves)
        {
            await Assert.That(curves.Length).IsEqualTo((int)expected[0]);
            var result = curves.Single();
            var left = result.Evaluate(result.DomainStart).X;
            var right = result.Evaluate(result.DomainEnd).X;
            await Assert.That(Math.Min(left, right)).IsEqualTo(Math.Min(expected[1], expected[^3])).Within(2 * tolerance);
            await Assert.That(Math.Max(left, right)).IsEqualTo(Math.Max(expected[1], expected[^3])).Within(2 * tolerance);
            for (var i = 1; i < expected.Length; i += 3)
            {
                var native = new Point3d(expected[i], expected[i + 1], expected[i + 2]);
                await Assert.That(AtX(result, native.X).OffsetFrom(native).Length).IsLessThanOrEqualTo(3 * tolerance);
            }
            return result;
        }
    }

    /// <summary>Returns an empty collection for the pinned disjoint-view result.</summary>
    [Test]
    public async Task Should_return_no_curves_when_the_projected_runs_are_disjoint()
    {
        var native = (await Reference())["disjoint"];
        var result = SurfaceIntersections.ReconstructFromProjections(Side(), Y, Plan(23), Z);
        await Assert.That(result.Length).IsEqualTo((int)native[0]);
    }

    /// <summary>Distinguishes invalid directions from a valid reconstruction with no curves.</summary>
    [Test]
    [Arguments("parallel")]
    [Arguments("antiparallel")]
    [Arguments("zero")]
    [Arguments("nonfinite")]
    public async Task Should_reject_directions_refused_by_the_reference(string scenario)
    {
        var native = (await Reference())[scenario];
        var (a, b) = scenario switch
        {
            "parallel" => (Y, Y),
            "antiparallel" => (Y, Y.Scale(-2)),
            "zero" => (default, Z),
            "nonfinite" => (Y, new Vector3d(double.NaN, 0, 1)),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };
        await Assert.That(native[0]).IsEqualTo(-1d);
        await Assert.That(() => SurfaceIntersections.ReconstructFromProjections(Side(), a, Plan(0), b))
            .Throws<ArgumentException>();
    }

    private static (BSplineCurve First, Vector3d FirstDirection, BSplineCurve Second, Vector3d SecondDirection)
        MakeCase(string scenario) => scenario switch
        {
            "cubic" => (Side(), Y, Plan(0), Z.Scale(3)),
            "model-scale" => (Bezier(new(-92.06693847750134, 0, -39.76423812596792),
                    new(0, 0, 18.451591211372346), new(73.55298836314594, 0, 15.024361734430357)),
                Y, Bezier(new(-16.758544054811637, -82.27159357644084, 0),
                    new(42.459806193714414, -83.42331426400659, 0), new(76.37870944288886, -34.86770213654586, 0)), Z),
            "oblique" => (Bezier(new(0, 50, 50), new(10, 52, 52)), new(0, 1, 1),
                Bezier(new(2, 6, 42), new(8, 10, 60)), Z.Scale(-1)),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };

    private static BSplineCurve Side() => Bezier(new(0, 0, 0), new(3, 0, 2), new(6, 0, -1), new(9, 0, 1));

    private static BSplineCurve Plan(double shift) => Bezier(new(shift - 3, 1, 0), new(shift + 2, 4, 0),
        new(shift + 7, 2, 0), new(shift + 12, 5, 0));

    private static BSplineCurve Bezier(params Point3d[] points)
    {
        var knots = new double[2 * points.Length];
        knots.AsSpan(points.Length).Fill(1);
        return new(points.Length - 1, points, knots);
    }

    private static Point3d AtX(BSplineCurve curve, double x)
    {
        var lo = curve.DomainStart;
        var hi = curve.DomainEnd;
        var increasing = curve.Evaluate(lo).X < curve.Evaluate(hi).X;
        for (var i = 0; i < 52; i++)
        {
            var mid = double.Lerp(lo, hi, .5);
            if ((curve.Evaluate(mid).X < x) == increasing)
                lo = mid;
            else
                hi = mid;
        }
        return curve.Evaluate(double.Lerp(lo, hi, .5));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("curves_from_projections", "TEDTOOLKIT_CURVES_FROM_PROJECTIONS_REFERENCE");
}
