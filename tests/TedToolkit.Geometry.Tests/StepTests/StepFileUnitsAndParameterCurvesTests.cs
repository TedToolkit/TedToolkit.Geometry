using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFileUnitsAndParameterCurvesTests
{
    private const string Primary = "GLOBAL_UNIT_ASSIGNED_CONTEXT((#112,#115))GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#116))";
    private const string Secondary = "GLOBAL_UNIT_ASSIGNED_CONTEXT((#110,#111))";

    [Test]
    [Arguments("FEMTO", "ATTO", 1e-15, 1e-18, false)]
    [Arguments("ATTO", "FEMTO", 1e-18, 1e-15, false)]
    [Arguments("FEMTO", "ATTO", 1e-15, 1e-18, true)]
    [Arguments("ATTO", "FEMTO", 1e-18, 1e-15, true)]
    public async Task File_topology_and_parameter_curves_accept_assigned_small_SI_units(string lengthPrefix,
        string anglePrefix, double lengthFactor, double angleFactor, bool throughConversion)
    {
        var lengthUnit = throughConversion ? 124 : 117;
        var angleUnit = throughConversion ? 126 : 118;
        var context = $"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{lengthUnit},#{angleUnit}))" +
            "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#119))";
        var units = $"""
            #117=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.{lengthPrefix}.,.METRE.));
            #118=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT(.{anglePrefix}.,.RADIAN.));
            #119=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(7.),$,'distance_accuracy_value','');
            #124=(CONVERSION_BASED_UNIT('length increment',#125)LENGTH_UNIT()NAMED_UNIT(*));
            #125=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.),#117);
            #126=(CONVERSION_BASED_UNIT('angle increment',#127)NAMED_UNIT(*)PLANE_ANGLE_UNIT());
            #127=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(5.),#118);
            """;
        var file = ReadFile(context, context, units);
        var length = lengthFactor * 1_000 * (throughConversion ? 2 : 1);
        var angle = angleFactor * (throughConversion ? 5 : 1);
        var expected = new StepFileUnits(length, angle, 7 * length);

        await Assert.That(file.Bodies.Select(body => body.Id).SequenceEqual(new ulong[] { 80, 81, 82 })).IsTrue();
        await Assert.That(file.Failures.Single().Id).IsEqualTo(83UL);
        await Assert.That(file.FallbackUnits).IsEqualTo(expected);
        await Assert.That(file.BodyUnits.Values.All(value => value == expected)).IsTrue();

        var curves = file.ParameterCurves.ByEdge[15];
        var cylindricalCurve = (StepFileUvCurve.Conic)curves.Single(curve => curve.Id == 66).Curve;
        await Assert.That(cylindricalCurve.Center.X).IsEqualTo(45 * angle).Within(angle * 1e-11);
        await Assert.That(cylindricalCurve.Center.Y).IsEqualTo(2 * length).Within(length * 1e-11);
        var planarCurve = (StepFileUvCurve.Spline)curves.Single(curve => curve.Id == 76).Curve;
        await Assert.That(planarCurve.Definition.ControlPoints[1].X).IsEqualTo(30 * length).Within(length * 1e-11);
        await Assert.That(planarCurve.Definition.ControlPoints[1].Y).IsEqualTo(1.5 * length).Within(length * 1e-11);
    }

    [Test]
    public async Task Unrecognized_assigned_prefix_preserves_the_body_failure()
    {
        const string unknown = "GLOBAL_UNIT_ASSIGNED_CONTEXT((#117,#111))";
        const string unit = "#117=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.UNKNOWN.,.METRE.));";
        var file = ReadFile(unknown, Secondary, unit);

        await Assert.That(file.Bodies.Select(body => body.Id).SequenceEqual(new ulong[] { 81, 82 })).IsTrue();
        await Assert.That(file.Failures.Single(failure => failure.Id == 80).Reason.Contains("UNKNOWN",
            StringComparison.Ordinal)).IsTrue();
        await Assert.That(file.BodyUnits.ContainsKey(80)).IsFalse();
        await Assert.That(file.FallbackUnits).IsEqualTo(new StepFileUnits());
    }

    [Test]
    [Arguments("multiple", Primary, Secondary)]
    [Arguments("single", Primary, Primary)]
    [Arguments("none", "", "")]
    public async Task File_contexts_choose_explicit_or_shared_fallback_units(string key, string first, string second)
    {
        var file = ReadFile(first, second);
        var native = await ReadNative();
        await Compare(file.BodyUnits.SelectMany(pair => new[] { (double)pair.Key, pair.Value.MillimetersPerLengthUnit,
            pair.Value.DistanceUncertaintyMillimeters ?? 0 }).ToArray(), native[$"file-units-{key}"], "effective body units");
        await Compare(file.Failures.Select(failure => (double)failure.Id).ToArray(), native[$"file-skipped-{key}"], "skipped roots");
        await Compare([
            file.UnitDiagnostics.Any(item => item.Message.StartsWith("No usable unit context", StringComparison.Ordinal)) ? 1 : 0,
            file.UnitDiagnostics.Any(item => item.Message.Contains("distinct unit contexts", StringComparison.Ordinal)) ? 1 : 0,
            .. file.UnitDiagnostics.Where(item => item.EntityId.HasValue).Select(item => (double)item.EntityId!.Value),
        ], native[$"file-unit-diagnostics-{key}"], "unit diagnostics");

        var expectedFallback = key == "single" ? new StepFileUnits(10, Math.PI / 180, .2) : new StepFileUnits();
        await Assert.That(file.FallbackUnits).IsEqualTo(expectedFallback);
        await Assert.That(file.BodyUnits[82]).IsEqualTo(expectedFallback);
        await Assert.That(file.BodyUnits[80].RadiansPerAngleUnit).IsEqualTo(key == "none" ? 1 : Math.PI / 180);
        await Assert.That(file.Failures.Single().Id).IsEqualTo(83UL);
        await Assert.That(file.ParameterCurves.Diagnostics.Length).IsEqualTo(2);
    }

    [Test]
    [Arguments("multiple", Primary, Secondary)]
    [Arguments("single", Primary, Primary)]
    [Arguments("none", "", "")]
    public async Task Edge_parameter_curves_keep_first_body_units_and_survive_individual_failures(string key, string first, string second)
    {
        var file = ReadFile(first, second);
        var index = file.ParameterCurves;
        var native = await ReadNative();
        await Compare(index.FaceSurfaces.SelectMany(pair => new[] { (double)pair.Key, pair.Value }).ToArray(),
            native[$"file-face-charts-{key}"], "source face charts");
        await Compare(index.Diagnostics.Select(item => (double)item.EntityId!.Value).ToArray(),
            native[$"file-pcurve-diagnostics-{key}"], "parameter curve diagnostics");
        var values = new List<double>();
        foreach (var (edge, curves) in index.ByEdge)
        {
            values.AddRange([edge, curves.Length]);
            foreach (var curve in curves)
                AddCurve(values, curve);
        }
        await Compare(values, native[$"file-pcurves-{key}"], "parameter curve data");

        var indexed = index.ByEdge[15];
        await Assert.That(indexed.Select(curve => curve.Id).SequenceEqual(new ulong[] { 56, 66, 76, 77 })).IsTrue();
        var conic = (StepFileUvCurve.Conic)indexed[1].Curve;
        var dot = conic.CosineAxis.X * conic.SineAxis.X + conic.CosineAxis.Y * conic.SineAxis.Y;
        await Assert.That(Math.Abs(dot) > 1e-12).IsEqualTo(key != "none");
        await Assert.That(indexed[0].Trim).IsEqualTo(new TrimIntervalRecord(0, 2));
        var retainedSpline = (StepFileUvCurve.Spline)indexed[2].Curve;
        await Assert.That(retainedSpline.Definition.Weights.SequenceEqual(new[] { 1d, 2d, 1d })).IsTrue();
        await Assert.That(index.ByEdge.Count).IsEqualTo(1);
    }

    private static StepTopologyFile ReadFile(string first, string second, string units = "")
    {
        var template = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_file_units_curves.stp"));
        var input = template.Replace("/*PRIMARY_CONTEXT*/", first, StringComparison.Ordinal)
            .Replace("/*SECONDARY_CONTEXT*/", second, StringComparison.Ordinal)
            .Replace("#120=", $"{units}\n#120=", StringComparison.Ordinal);
        return new StepGeometryRecordReader(StepPart21.Parse(input)).ReadFileTopology();
    }

    private static void AddCurve(List<double> values, StepFileParameterCurve curve)
    {
        values.Add(curve.SurfaceId);
        switch (curve.Curve)
        {
            case StepFileUvCurve.Line line:
                values.AddRange([0, line.Origin.X, line.Origin.Y, line.Direction.X, line.Direction.Y]);
                break;
            case StepFileUvCurve.Conic conic:
                values.AddRange([1, conic.Center.X, conic.Center.Y, conic.CosineAxis.X, conic.CosineAxis.Y,
                    conic.SineAxis.X, conic.SineAxis.Y]);
                break;
            case StepFileUvCurve.Spline spline:
                var definition = spline.Definition;
                values.AddRange([2, definition.Degree, definition.ControlPoints.Length, definition.Knots.Values.Length]);
                foreach (var point in definition.ControlPoints)
                    values.AddRange([point.X, point.Y]);
                values.AddRange(definition.Knots.Values);
                values.AddRange(definition.Knots.Multiplicities.Select(static count => (double)count));
                values.AddRange(definition.Weights);
                break;
        }
        values.Add(curve.Trim.HasValue ? 1 : 0);
        if (curve.Trim is { } trim)
            values.AddRange([trim.Start, trim.End]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("step_file_import", "TEDTOOLKIT_STEP_FILE_IMPORT_REFERENCE");

    private static async Task Compare(IReadOnlyList<double> actual, IReadOnlyList<double> expected, string subject)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Count).Because(subject);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-14 * Math.Max(Math.Abs(expected[i]), 1))
                .Because($"{subject}, value {i}");
    }
}
