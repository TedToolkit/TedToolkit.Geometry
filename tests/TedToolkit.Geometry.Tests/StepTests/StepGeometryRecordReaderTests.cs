using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepGeometryRecordReaderTests
{
    [Test]
    public async Task Placements_keep_authored_ratios_and_optional_directions()
    {
        var (reader, convert) = ReadExchange();
        var native = await ReadNative();
        foreach (var id in new ulong[] { 23, 24, 25, 47, 54 })
            await Compare(Placement(reader.ReadPlacement(id)), native[$"authored-frame-{id}"]);
        foreach (var id in new ulong[] { 46, 70 })
        {
            var axis = reader.ReadAxis(id);
            await Compare([.. Values(axis.Origin), .. Optional(axis.Direction)], native[$"authored-axis-{id}"]);
        }

        await Compare(Values(reader.ReadDirection(69)), native["authored-direction"]);
        await Assert.That(reader.ReadPlacement(54).Axis).IsNull();
        await Assert.That(reader.ReadPlacement(54).ReferenceDirection).IsNull();
        await Assert.That(convert.ReadFrame(54).ZAxis).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(convert.ReadAxis(46).Direction).IsEqualTo(new Vector3d(0, 0, 1));
    }

    [Test]
    public async Task Analytic_curves_and_surfaces_keep_authored_parameters()
    {
        var (reader, convert) = ReadExchange();
        var native = await ReadNative();
        foreach (var id in new ulong[] { 30, 31, 32, 33, 34, 55 })
            await Compare(Curve(reader.ReadAnalyticCurve(id)), native[$"authored-curve-{id}"]);
        foreach (var id in new ulong[] { 35, 36, 38, 39, 40, 56, 57, 58 })
            await Compare(Surface(reader.ReadAnalyticSurface(id)), native[$"authored-surface-{id}"]);

        var parabola = convert.ReadCurve(55);
        var origin = convert.ReadPoint(28);
        var focal = ((StepAnalyticCurveRecord.Parabola)reader.ReadAnalyticCurve(55)).FocalDistance;
        var point = parabola.Evaluate(1);
        await Compare([point.X, point.Y, point.Z], [origin.X + focal, origin.Y + 2 * focal, origin.Z]);
        await Assert.That(((ConeSurface3d)convert.ReadSurface(56)).HalfAngleRadians).IsLessThan(0);
        await Assert.That(((ToroidalSurface3d)convert.ReadSurface(57)).SelectOuter).IsFalse();
        await Assert.That(((ToroidalSurface3d)convert.ReadSurface(58)).SelectOuter).IsTrue();
    }

    [Test]
    public async Task Parameter_chart_scales_points_and_vectors_and_distinguishes_cached_units()
    {
        var (reader, convert) = ReadExchange();
        var native = await ReadNative();
        var angle = reader.RadiansPerAngleUnit;
        var length = reader.MillimetersPerLengthUnit;
        var mixedUnits = new Coordinate2(angle, length);
        var angularUnits = new Coordinate2(angle, angle);
        var mixed = (StepAnalyticCurveRecord.Line)reader.ReadAnalyticCurve(61, mixedUnits);
        var angular = reader.ReadAnalyticCurve(61, angularUnits);
        var surface = reader.ReadAnalyticSurface(36);
        await Compare(Curve(mixed), native["authored-pcurve-63"]);
        await Compare(Curve(angular), native["authored-pcurve-64"]);
        await Compare(Curve(reader.ReadAnalyticCurve(65, angularUnits)), native["authored-pcurve-67"]);
        await Compare([
            ReferenceEquals(mixed, reader.ReadAnalyticCurve(61, mixedUnits)) ? 1 : 0,
            ReferenceEquals(mixed, angular) ? 1 : 0,
            ReferenceEquals(surface, reader.ReadAnalyticSurface(36)) ? 1 : 0,
        ], native["authored-sharing"]);

        var uv = convert.ReadParameterCurve(63).Evaluate(1);
        await Compare([uv.X, uv.Y], [5 * angle, 7 * length]);
        var spherical = convert.ReadParameterCurve(64).Evaluate(1);
        await Compare([spherical.X, spherical.Y], [5 * angle, 7 * angle]);
    }

    [Test]
    public async Task Invalid_records_fail_before_kernel_conversion()
    {
        var (reader, convert) = ReadExchange();
        var native = await ReadNative();
        await Compare([1, 1, 1, 1], native["authored-errors"]);
        await Assert.That(() => reader.ReadDirection(42)).Throws<StepGeometryDataException>();
        await Assert.That(() => reader.ReadAnalyticCurve(44)).Throws<StepGeometryDataException>();
        await Assert.That(() => reader.ReadAnalyticCurve(45)).Throws<StepGeometryDataException>();
        await Assert.That(() => reader.ReadAnalyticCurve(65, new(reader.RadiansPerAngleUnit, reader.MillimetersPerLengthUnit)))
            .Throws<NotSupportedException>();
        await Assert.That(() => convert.ReadCurve(44)).Throws<StepGeometryException>();
        await Assert.That(() => convert.ReadParameterCurve(68)).Throws<NotSupportedException>();
    }

    private static (StepGeometryRecordReader Record, StepGeometryReader Convert) ReadExchange()
    {
        var exchange = StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_analytic.stp")));
        var convert = new StepGeometryReader(exchange, 9);
        return (new(exchange, convert.Context.MillimetersPerLengthUnit, convert.Context.RadiansPerAngleUnit), convert);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("step_exchange", "TEDTOOLKIT_STEP_EXCHANGE_SOLIDCORE_REFERENCE");

    private static async Task Compare(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-14 * Math.Max(1e-20, Math.Abs(expected[i])));
    }

    private static double[] Values(Coordinate3 value) => [value.X, value.Y, value.Z];

    private static double[] Optional(Coordinate3? value) => value is { } coordinates ? [1, .. Values(coordinates)] : [0, 0, 0, 0];

    private static double[] Placement(StepPlacementRecord value) =>
        [.. Values(value.Origin), .. Optional(value.Axis), .. Optional(value.ReferenceDirection)];

    private static double[] Curve(StepAnalyticCurveRecord curve) => curve switch
    {
        StepAnalyticCurveRecord.Line line => [.. Values(line.Origin), .. Values(line.Vector.Orientation),
            line.Vector.Magnitude, .. Values(line.Vector.Scale)],
        StepAnalyticCurveRecord.Circle circle => [.. Placement(circle.Placement), circle.Radius],
        StepAnalyticCurveRecord.Ellipse ellipse => [.. Placement(ellipse.Placement), ellipse.FirstSemiaxis, ellipse.SecondSemiaxis],
        StepAnalyticCurveRecord.Parabola parabola => [.. Placement(parabola.Placement), parabola.FocalDistance],
        StepAnalyticCurveRecord.Hyperbola hyperbola => [.. Placement(hyperbola.Placement), hyperbola.Semiaxis, hyperbola.ImaginarySemiaxis],
        _ => throw new InvalidOperationException(),
    };

    private static double[] Surface(StepAnalyticSurfaceRecord surface) => surface switch
    {
        StepAnalyticSurfaceRecord.Plane => Placement(surface.Placement),
        StepAnalyticSurfaceRecord.Cylinder cylinder => [.. Placement(surface.Placement), cylinder.Radius],
        StepAnalyticSurfaceRecord.Cone cone => [.. Placement(surface.Placement), cone.RadiusAtOrigin, cone.HalfAngleRadians],
        StepAnalyticSurfaceRecord.Sphere sphere => [.. Placement(surface.Placement), sphere.Radius],
        StepAnalyticSurfaceRecord.Torus torus => [.. Placement(surface.Placement), torus.MajorRadius, torus.MinorRadius,
            torus.SelectOuter switch { true => 1, false => 0, null => -1 }],
        _ => throw new InvalidOperationException(),
    };
}
