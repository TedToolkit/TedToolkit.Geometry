namespace TedToolkit.Geometry.Tests;

internal sealed class FindParallelTangentsTests
{
    /// <summary>Compares qualifying parameters on polynomial, rational, spatial and linear splines.</summary>
    [Test]
    [Arguments(0, 1)]
    [Arguments(1, 1)]
    [Arguments(2, 0)]
    [Arguments(3, 1)]
    [Arguments(4, 0)]
    [Arguments(5, 1)]
    [Arguments(6, 1)]
    [Arguments(7, 2)]
    public async Task Should_match_native_parallel_tangent_witnesses(int scenario, int count)
    {
        var native = (await CurvatureSampleReference.Read())[$"curve-parallel-tangents-{scenario}"];
        Vector3d direction = scenario switch
        {
            1 => new(-1, 0, 0), 2 => new(0, 0, 1), 3 => new(-1, 1, 0), _ => new(1, 0, 0),
        };
        var curve = MakeCurve(scenario);
        var hits = curve.FindParallelTangents(direction, angleToleranceRadians: 1e-8);

        await Assert.That(hits.Length).IsEqualTo(count);
        await Assert.That(hits.Length != 0).IsEqualTo(native[0] != 0);
        foreach (var hit in hits)
        {
            await Assert.That(hit.AngularError).IsLessThanOrEqualTo(1e-8);
            var hasNativeWitness = Enumerable.Range(0, (int)native[0]).Any(i =>
                hit.Parameters.Min - 1e-6 <= native[2 + i * 2] && native[1 + i * 2] <= hit.Parameters.Max + 1e-6);
            await Assert.That(hasNativeWitness).IsTrue();
        }
        if (scenario == 5)
            await Assert.That(hits[0].Parameters).IsEqualTo(new ParameterInterval(0, 1));
        if (scenario == 7)
        {
            await Assert.That(hits[0].Parameters.Min).IsEqualTo(.25).Within(1e-12);
            await Assert.That(hits[1].Parameters.Min).IsEqualTo(.75).Within(1e-12);
        }
    }

    /// <summary>Checks angular tolerance, the search interval, and rejection of zero-speed candidates.</summary>
    [Test]
    public async Task Should_report_regular_minima_and_respect_angular_tolerance()
    {
        var curve = MakeCurve(0);
        var axis = new Vector3d(1, 0, 1e-5);
        var hit = curve.FindParallelTangents(axis, 2e-5).Single();
        await Assert.That(hit.Parameters.Min).IsEqualTo(.5).Within(1e-12);
        await Assert.That(hit.AngularError).IsEqualTo(Math.Atan(1e-5)).Within(1e-12);
        await Assert.That(curve.FindParallelTangents(axis, 1e-6)).IsEmpty();
        await Assert.That(curve.FindParallelTangents(new(1, 0, 0), interval: new(0, .4))).IsEmpty();

        var stationary = new BSplineCurve(3, [default, new(-.5, .25, 0), new(-.5, 0, 0), new(0, .25, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        await Assert.That(stationary.EvaluateWithDerivative(.5).Derivative.Length).IsLessThan(1e-12);
        await Assert.That(stationary.FindParallelTangents(new(1, 0, 0))).IsEmpty();
        await Assert.That(() => curve.FindParallelTangents(default)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => curve.FindParallelTangents(new(1, 0, 0), cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Checks that a parallel span retains its own side at a change in knot direction.</summary>
    [Test]
    public async Task Should_keep_parallel_spans_on_their_side_of_a_knot()
    {
        var curve = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]);
        var horizontal = curve.FindParallelTangents(new(1, 0, 0)).Single();
        var vertical = curve.FindParallelTangents(new(0, 1, 0)).Single();
        await Assert.That(horizontal.Parameters).IsEqualTo(new ParameterInterval(0, .5));
        await Assert.That(vertical.Parameters).IsEqualTo(new ParameterInterval(.5, 1));
    }

    /// <summary>Compares extrusion tangency findings and checks a bounded subinterval without the singularity.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_report_native_profile_tangency_in_an_extrusion(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-profile-tangency-{scenario}"];
        Vector3d sweep = scenario switch { 1 => new(-1, 0, 0), 2 => new(0, 1, 0), 3 => new(0, 0, 1), _ => new(1, 0, 0) };
        var extrusion = new LinearExtrusionSurface3d(MakeCurve(0), sweep);
        var result = extrusion.CheckGeometry(new(0, 0, 1, 2));
        await Assert.That(result.HasFlag(LinearExtrusionGeometryIssues.ParallelProfileTangent)).IsEqualTo(native[0] != 0);
        await Assert.That(extrusion.CheckGeometry(new(.1, 0, .4, 2))).IsEqualTo(LinearExtrusionGeometryIssues.None);
    }

    private static BSplineCurve MakeCurve(int scenario) => scenario switch
    {
        3 => new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]),
        4 => new(2, [default, new(1, 1, 0), new(2, 0, 2)], [0, 0, 0, 1, 1, 1]),
        5 => new(1, [default, new(2, 0, 0)], [0, 0, 1, 1]),
        6 => new(3, [default, new(1, -.5, .25), new(2, -.5, 0), new(3, 0, .25)], [0, 0, 0, 0, 1, 1, 1, 1]),
        7 => new(3, [default, new(1, .1875, 0), new(2, -.125, 0), new(3, .0625, 0)], [0, 0, 0, 0, 1, 1, 1, 1]),
        _ => new(2, [default, new(1, 1, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]),
    };
}
