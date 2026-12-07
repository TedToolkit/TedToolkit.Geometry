using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MoveControlPointTests
{
    /// <summary>Checks which repeated points are tied, including periodic knots with unequal spans.</summary>
    [Test]
    [Arguments("open", 0)]
    [Arguments("first", 0)]
    [Arguments("copy", 6)]
    [Arguments("nonuniform", 7)]
    [Arguments("unwrapped", 0)]
    [Arguments("irregular", 0)]
    [Arguments("polyline", 0)]
    public async Task Should_move_only_the_native_control_and_its_tied_copy(string name, int index)
    {
        var periodic = ControlPolygonReference.Closed();
        var open = ControlPolygonReference.Open();
        var profile = ControlPolygonReference.Profile;
        CurveRecord source = name switch
        {
            "open" => open,
            "polyline" => new PolylineRecord([profile[0], profile[1], profile[0]]),
            "nonuniform" => periodic with { Knots = [.. ControlPolygonReference.Nonuniform] },
            "irregular" => periodic with { Knots = [.. ControlPolygonReference.Irregular()] },
            "unwrapped" => periodic with { Controls = periodic.Controls.SetItem(7, new(5, 1, 0)) },
            _ => periodic,
        };
        var moved = CurveOperations.MoveControlPoint(source, index, new(.3, .75, -.25));
        await ControlPolygonReference.CheckRecord(moved, (await EditPointFitReference.Read())[$"cv-move-{name}"]);
        if (name is "first" or "copy" or "nonuniform")
            await ControlPolygonReference.CheckSeam((BSplineCurve)CurveConverter.ToKernel(moved));
    }

    /// <summary>Checks the knot-period test independently of coordinate repetition in the polygon.</summary>
    [Test]
    public async Task Should_distinguish_periodic_knots_from_unclamped_aperiodic_knots()
    {
        var native = (await EditPointFitReference.Read())["cv-period-tests"];
        bool[] managed = [SplineKnots.IsPeriodic(ControlPolygonReference.Closed().Knots.AsSpan(), 3),
            SplineKnots.IsPeriodic(ControlPolygonReference.Nonuniform, 3), SplineKnots.IsPeriodic(ControlPolygonReference.Irregular(), 3),
            SplineKnots.IsPeriodic([0, 0, 0, 1, 1, 1], 2), SplineKnots.IsPeriodic([.. Enumerable.Repeat(double.NaN, 12)], 3)];
        for (var i = 0; i < managed.Length; i++)
            await Assert.That(managed[i]).IsEqualTo(native[i] == 1);
    }
}
