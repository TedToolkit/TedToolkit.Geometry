using System.Collections.Immutable;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetJointParametersTests
{
    /// <summary>Checks that a knot meets the degree threshold and lies strictly inside the requested interval.</summary>
    [Test]
    [Arguments("plain", 0d, 1d)]
    [Arguments("open", .4, .8)]
    [Arguments("subinterval", .4, 1d)]
    [Arguments("rational", 0d, 1d)]
    [Arguments("periodic", 0d, 4d)]
    [Arguments("expanded-interval", -2d, 6d)]
    public async Task Should_report_native_joints_once_in_knot_order(string name, double start, double end)
    {
        ImmutableArray<double> knots = [0, 0, 0, .2, .4, .4, .8, .8, .8, 1, 1, 1];
        CurveRecord curve = name switch
        {
            "rational" => new HomogeneousSplineCurveRecord(2, [.. Enumerable.Repeat(new HomogeneousCoordinate3(default, .5), 9)], knots),
            "periodic" or "expanded-interval" => new SplineCurveRecord(1, [.. new Coordinate3[5]], [-1, 0, 1, 2, 3, 4, 5], []),
            _ => new SplineCurveRecord(2, [.. new Coordinate3[9]], knots, []),
        };

        var native = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var expected = native[$"joints-{name}"];
        var actual = CurveOperations.GetJointParameters(curve, start, end);

        await Assert.That(actual.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i + 1]);
    }

    /// <summary>Checks that analytic curves refuse a spline-specific continuity query.</summary>
    [Test]
    public async Task Should_reject_a_segment_record()
    {
        Action query = () => CurveOperations.GetJointParameters(new SegmentRecord(default, new(1, 0, 0)), 0, 1);
        await Assert.That(query).Throws<ArgumentException>();
    }
}
