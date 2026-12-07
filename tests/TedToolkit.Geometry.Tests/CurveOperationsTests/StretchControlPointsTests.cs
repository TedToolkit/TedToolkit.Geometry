using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class StretchControlPointsTests
{
    /// <summary>Checks linear shares, uniform movement, projection, and deduplication of periodic picks.</summary>
    [Test]
    [Arguments("length", 0, 2, false)]
    [Arguments("both", 2, 1, false)]
    [Arguments("uniform", 0, 2, false)]
    [Arguments("plane", 0, 2, true)]
    [Arguments("periodic", 5, 7, true)]
    [Arguments("empty", 5, 7, true)]
    public async Task Should_match_native_control_polygon_falloff(string name, int pivot, int handle, bool project)
    {
        int[] selected = name switch
        {
            "uniform" => [0, 2, 2],
            "plane" => [0, 1, 2, 3, 4],
            "periodic" => [0, 5, 1, 6, 2, 7, 3],
            "empty" => [],
            _ => [0, 1, 2, 3],
        };
        CurveRecord source = name switch
        {
            "length" or "both" => new PolylineRecord([default, new(1, 0, 0), new(4, 0, 0), new(6, 0, 0)]),
            "periodic" or "empty" => ControlPolygonReference.Closed(),
            _ => ControlPolygonReference.Open(),
        };
        var mode = name == "uniform" ? CurveControlStretch.Uniform : CurveControlStretch.Linear;
        var moved = CurveOperations.StretchControlPoints(source, selected, pivot, handle, new(0, 4, 3), mode, project ? new(0, 0, 2) : null);
        await ControlPolygonReference.CheckRecord(moved, (await EditPointFitReference.Read())[$"cv-stretch-{name}"]);
        if (name == "periodic")
        {
            var unique = (SplineCurveRecord)CurveOperations.StretchControlPoints(source, [0, 1, 2, 3], 0, 2, new(0, 4, 3),
                planeNormal: new(0, 0, 2));
            await Assert.That(unique.Controls.SequenceEqual(((SplineCurveRecord)moved).Controls)).IsTrue();
            await ControlPolygonReference.CheckSeam((BSplineCurve)CurveConverter.ToKernel(moved));
        }
    }

    /// <summary>Checks invalid control indices and spline degrees, and rejects collapsed or out-of-range drags.</summary>
    [Test]
    public async Task Should_refuse_invalid_control_edits()
    {
        var closed = ControlPolygonReference.Closed();
        var open = ControlPolygonReference.Open();
        var stationary = new PolylineRecord([default, default, default]);
        var rational = RebuildCurveReference.Arc();
        var profile = ControlPolygonReference.Profile;
        await Assert.That((await EditPointFitReference.Read())["cv-invalid"].All(value => value == 1)).IsTrue();

        Action shortSpline = () => CurveOperations.CreateControlPointSpline(profile[..1], 3);
        Action invalidDegree = () => CurveOperations.CreateControlPointSpline(profile, 18);
        Action invalidIndex = () => CurveOperations.MoveControlPoint(closed, 8, default);
        Action invalidPosition = () => CurveOperations.MoveControlPoint(open, 0, new(1e9 + 1, 0, 0));
        Action rationalMove = () => CurveOperations.MoveControlPoint(rational, 0, default);
        Action aliasPivot = () => CurveOperations.StretchControlPoints(closed, [0], 0, 5, new(0, 4, 3));
        Action collapsedReach = () => CurveOperations.StretchControlPoints(stationary, [0], 0, 2, new(0, 4, 3));
        Action invalidPick = () => CurveOperations.StretchControlPoints(open, [8], 0, 2, new(0, 4, 3));
        Action zeroPlane = () => CurveOperations.StretchControlPoints(open, [1], 0, 2, new(0, 4, 3), planeNormal: new Vector3d());
        Action exceedsLimit = () => CurveOperations.StretchControlPoints(open, [2], 0, 2, new(1e9, 0, 0), CurveControlStretch.Uniform);
        await Assert.That(shortSpline).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidDegree).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidIndex).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidPosition).Throws<ArgumentException>();
        await Assert.That(rationalMove).Throws<ArgumentException>();
        await Assert.That(aliasPivot).Throws<ArgumentException>();
        await Assert.That(collapsedReach).Throws<ArgumentException>();
        await Assert.That(invalidPick).Throws<ArgumentOutOfRangeException>();
        await Assert.That(zeroPlane).Throws<ArgumentException>();
        await Assert.That(exceedsLimit).Throws<ArgumentException>();
    }
}

internal static class ControlPolygonReference
{
    internal static Coordinate3[] Profile { get; } = [default, new(2, 0, 0), new(4, 1, 0), new(2, 3, 0), new(-1, 2, 0)];

    internal static double[] Nonuniform { get; } = [-.6, -.4, -.2, 0, .1, .4, .6, .8, 1, 1.1, 1.4, 1.6];

    internal static double[] Irregular()
    {
        var knots = (double[])Nonuniform.Clone();
        knots[4] += .005;
        return knots;
    }

    internal static SplineCurveRecord Open() => CurveOperations.CreateControlPointSpline(Profile, 3);

    internal static SplineCurveRecord Closed() => CurveOperations.CreateClosedControlPointSpline(Profile, 3);

    internal static async Task CheckRecord(CurveRecord curve, double[] native)
    {
        if (curve is SplineCurveRecord spline)
        {
            await EditPointFitReference.CheckRecord(spline, native);
            return;
        }
        var polyline = (PolylineRecord)curve;
        await Assert.That(native[0]).IsEqualTo(0d);
        await Assert.That(polyline.Points.Length).IsEqualTo((int)native[1]);
        for (var i = 0; i < polyline.Points.Length; i++)
        {
            var actual = polyline.Points[i];
            var j = 2 + 3 * i;
            await Assert.That(actual.X).IsEqualTo(native[j]).Within(1e-12);
            await Assert.That(actual.Y).IsEqualTo(native[j + 1]).Within(1e-12);
            await Assert.That(actual.Z).IsEqualTo(native[j + 2]).Within(1e-12);
        }
    }

    internal static async Task CheckSeam(BSplineCurve curve)
    {
        var left = new Vector3d[2];
        var right = new Vector3d[2];
        var a = curve.EvaluateDerivatives(curve.DomainStart, left);
        var b = curve.EvaluateDerivatives(curve.DomainEnd, right);
        await Assert.That(a.OffsetFrom(b).Length).IsLessThan(1e-12);
        for (var i = 0; i < left.Length; i++)
            await Assert.That(left[i].Subtract(right[i]).Length).IsLessThan(1e-11);
    }
}
