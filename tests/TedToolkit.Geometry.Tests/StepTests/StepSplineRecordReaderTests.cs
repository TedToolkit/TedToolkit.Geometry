using System.Collections.Immutable;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineRecordReaderTests
{
    [Test]
    public async Task Spline_records_keep_distinct_knots_authored_forms_and_control_order()
    {
        var (reader, convert) = ReadExchange();
        var native = await ReadNative();
        foreach (var id in new ulong[] { 20, 21, 22, 23, 24, 25, 76, 85, 87 })
            await Compare(Curve(reader.ReadSplineCurve(id)), native[$"authored-spline-curve-{id}"], $"curve #{id}");
        foreach (var id in new ulong[] { 40, 41, 42, 43, 44, 45, 77 })
            await Compare(Surface(reader.ReadSplineSurface(id)), native[$"authored-spline-surface-{id}"], $"surface #{id}");
        await Compare(Coordinates(reader.ReadPolyline(26)), native["authored-polyline"], "polyline");

        var curve = reader.ReadSplineCurve(20);
        var surface = reader.ReadSplineSurface(40);
        await Compare([
            ReferenceEquals(curve, reader.ReadSplineCurve(20)) ? 1 : 0,
            ReferenceEquals(surface, reader.ReadSplineSurface(40)) ? 1 : 0,
        ], native["authored-spline-sharing"], "entity identity");
        await Assert.That(reader.ReadSplineCurve(76).Closed).IsEqualTo(StepLogical.True);
        await Assert.That(reader.ReadSplineSurface(77).Form).IsEqualTo(StepSplineSurfaceForm.GeneralizedCone);
        await Assert.That(() => convert.ReadCurve(85)).Throws<StepGeometryException>();
    }

    [Test]
    public async Task Trim_records_keep_both_selectors_and_signed_order_before_projection()
    {
        var (reader, convert) = ReadExchange();
        var native = await ReadNative();
        foreach (var id in new ulong[] { 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 69, 75, 86 })
            await Compare(Trim(reader.ReadTrimmedCurve(id)), native[$"authored-trim-{id}"], $"curve trim #{id}");
        foreach (var id in new ulong[] { 50, 51, 52 })
        {
            var trim = reader.ReadRectangularTrim(id);
            await Compare([trim.First.X, trim.First.Y, trim.Last.X, trim.Last.Y, trim.USense ? 1 : 0, trim.VSense ? 1 : 0],
                native[$"authored-rectangle-{id}"], $"rectangle #{id}");
        }
        await Assert.That(reader.ReadTrimmedCurve(34).BasisId).IsEqualTo(30UL);
        await Assert.That(reader.ReadRectangularTrim(51).BasisId).IsEqualTo(50UL);
        await Assert.That(() => convert.ReadCurve(69)).Throws<StepGeometryException>();
        await Assert.That(() => convert.ReadCurve(75)).Throws<StepGeometryException>();
        var circle = (StepTrimmedCurve)convert.ReadCurve(86);
        await Assert.That(circle.Interval.Max).IsEqualTo(Math.PI / 2);
    }

    [Test]
    public async Task Parameter_chart_controls_and_cartesian_selectors_use_the_basis_units()
    {
        var (reader, convert) = ReadExchange();
        var native = await ReadNative();
        foreach (var (pcurveId, basisId) in new (ulong, ulong)[] { (83, 6), (84, 41) })
        {
            var factors = reader.ReadSurfaceParameterUnits(basisId);
            var trim = reader.ReadTrimmedCurve(81, factors);
            await Compare(Trim(trim), native[$"authored-chart-trim-{pcurveId}"], $"chart trim #{pcurveId}");
            var spline = reader.ReadSplineCurve(trim.BasisId, factors);
            await Compare(Curve(spline), native[$"authored-chart-spline-{pcurveId}"], $"chart spline #{pcurveId}");
            var restored = convert.ReadParameterCurve(pcurveId);
            var end = restored.Evaluate(1);
            await Compare([end.X, end.Y], [spline.ControlPoints[1].X, spline.ControlPoints[1].Y], $"lift input #{pcurveId}");
        }

        var mixed = reader.ReadSplineCurve(80, reader.ReadSurfaceParameterUnits(6));
        var plain = reader.ReadSplineCurve(80, reader.ReadSurfaceParameterUnits(41));
        await Assert.That(ReferenceEquals(mixed, plain)).IsFalse();
        await Assert.That(mixed.Knots.Values.SequenceEqual(plain.Knots.Values)).IsTrue();
    }

    [Test]
    public async Task Malformed_splines_and_trim_cycles_fail_in_record()
    {
        var (reader, _) = ReadExchange();
        var native = await ReadNative();
        foreach (var id in new ulong[] { 60, 61, 62, 63, 64, 72 })
        {
            await Compare([1], native[$"authored-reject-{id}"], $"curve #{id} refusal");
            await Assert.That(() => reader.ReadSplineCurve(id)).Throws<StepGeometryDataException>();
        }
        foreach (var id in new ulong[] { 65, 70, 73 })
        {
            await Compare([1], native[$"authored-reject-{id}"], $"trim #{id} refusal");
            await Assert.That(() => reader.ReadTrimmedCurve(id)).Throws<StepGeometryDataException>();
        }
        foreach (var id in new ulong[] { 66, 71 })
        {
            await Compare([1], native[$"authored-reject-{id}"], $"surface #{id} refusal");
            await Assert.That(() => reader.ReadSplineSurface(id)).Throws<StepGeometryDataException>();
        }
        await Compare([1], native["authored-reject-67"], "degenerate polyline refusal");
        await Assert.That(() => reader.ReadPolyline(67)).Throws<StepGeometryDataException>();
        await Compare([1], native["authored-reject-68"], "rectangular trim cycle refusal");
        await Assert.That(() => reader.ReadRectangularTrim(68)).Throws<StepGeometryDataException>();
    }

    private static double[] Curve(StepSplineCurveRecord spline) =>
        [spline.Degree, spline.ControlPoints.Length, spline.Knots.Values.Length, (int)spline.Form,
            (int)spline.Closed, (int)spline.SelfIntersecting, (int)spline.KnotSpecification,
            .. Coordinates(spline.ControlPoints), .. spline.Knots.Values, .. Copies(spline.Knots), .. spline.Weights];

    private static double[] Surface(StepSplineSurfaceRecord spline) =>
        [spline.DegreeU, spline.DegreeV, spline.CountU, spline.CountV, spline.KnotsU.Values.Length, spline.KnotsV.Values.Length,
            (int)spline.Form, (int)spline.ClosedU, (int)spline.ClosedV, (int)spline.SelfIntersecting, (int)spline.KnotSpecification,
            .. Coordinates(spline.ControlPoints), .. spline.KnotsU.Values, .. Copies(spline.KnotsU),
            .. spline.KnotsV.Values, .. Copies(spline.KnotsV), .. spline.Weights];

    private static double[] Trim(StepTrimmedCurveRecord trim)
    {
        var values = new List<double> { trim.SenseAgreement ? 1 : 0, (int)trim.Preference, trim.Trim1.Length, trim.Trim2.Length };
        foreach (var selection in trim.Trim1.Concat(trim.Trim2))
            values.AddRange(selection switch
            {
                StepTrimRecord.Cartesian point => [0, point.Point.X, point.Point.Y, point.Point.Z],
                StepTrimRecord.Parameter parameter => [1, parameter.Value],
                _ => throw new InvalidOperationException(),
            });
        return values.ToArray();
    }

    private static IEnumerable<double> Copies(StepKnotVector vector) => vector.Multiplicities.Select(static copy => (double)copy);

    private static double[] Coordinates(ImmutableArray<Coordinate3> points)
    {
        var values = new double[points.Length * 3];
        for (var i = 0; i < points.Length; i++)
        {
            values[i * 3] = points[i].X;
            values[i * 3 + 1] = points[i].Y;
            values[i * 3 + 2] = points[i].Z;
        }
        return values;
    }

    private static (StepGeometryRecordReader Record, StepGeometryReader Convert) ReadExchange()
    {
        var exchange = StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_splines.stp")));
        var convert = new StepGeometryReader(exchange, 103);
        return (new(exchange, convert.Context.MillimetersPerLengthUnit, convert.Context.RadiansPerAngleUnit), convert);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("step_splines", "TEDTOOLKIT_STEP_SPLINES_SOLIDCORE_REFERENCE");

    private static async Task Compare(double[] actual, double[] expected, string subject)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(subject);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-14 * Math.Max(1e-20, Math.Abs(expected[i])))
                .Because($"{subject}, value {i}");
    }
}
