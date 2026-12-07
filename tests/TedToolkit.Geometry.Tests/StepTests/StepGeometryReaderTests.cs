using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepGeometryReaderTests
{
    [Test]
    public async Task Should_only_use_distance_uncertainty_for_the_representation_context()
    {
        foreach (var (references, expected) in new (string, double?)[]
        {
            ("#20,#21,#22", 1e-4),
            ("#21,#22", null),
            ("#21,#20", 1e-4),
            ("#21,#23,#22", .2),
            ("#20,#24,#22", null),
        })
        {
            var exchange = StepPart21.Parse($"""
                ISO-10303-21;HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;
                #1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.));
                #2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
                #3=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
                #4=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
                #20=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04),#4,'distance','');
                #21=UNCERTAINTY_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.1),#2,'angle','');
                #22=UNCERTAINTY_MEASURE_WITH_UNIT(SOLID_ANGLE_MEASURE(0.2),#3,'solid angle','');
                #23=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.E-04),$,'distance','');
                #24=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.),#1,'distance','');
                #100=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(({references}))
                    GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3))REPRESENTATION_CONTEXT('',''));
                ENDSEC;END-ISO-10303-21;
                """);
            var context = new StepGeometryReader(exchange, 100).Context;
            await Assert.That(context.MillimetersPerLengthUnit).IsEqualTo(1000d);
            await Assert.That(context.RadiansPerAngleUnit).IsEqualTo(1d);
            await Assert.That(context.DistanceUncertaintyMillimeters).IsEqualTo(expected).Because(references);
        }
    }

    [Test]
    public async Task Should_resolve_context_scales_and_distance_uncertainty_before_reading_geometry()
    {
        var exchange = ReadExchange();
        var reader = new StepGeometryReader(exchange, 9);
        var metric = StepRepresentationContext.Read(exchange, 10);
        var absent = StepRepresentationContext.Read(exchange, 999);
        var rust = await ReadRust();

        await Compare([reader.Context.MillimetersPerLengthUnit, reader.Context.RadiansPerAngleUnit,
            reader.Context.DistanceUncertaintyMillimeters!.Value, metric.MillimetersPerLengthUnit, metric.RadiansPerAngleUnit,
            metric.DistanceUncertaintyMillimeters is null ? 0 : 1, absent.MillimetersPerLengthUnit, absent.RadiansPerAngleUnit],
            rust["units"], "representation units");
        await Assert.That(reader.Context.MillimetersPerLengthUnit).IsEqualTo(25.4);
        await Assert.That(reader.Context.RadiansPerAngleUnit).IsEqualTo(Math.PI / 180);
        await Assert.That(absent).IsEqualTo(new StepRepresentationContext());
        await Assert.That(StepRepresentationContext.ReadUnit(exchange, 4)).IsEqualTo((StepUnitKind.Length, 25.4));
        await Assert.That(StepRepresentationContext.ReadUnit(exchange, 6)).IsEqualTo((StepUnitKind.PlaneAngle, Math.PI / 180));
        await Assert.That(StepRepresentationContext.ReadUnit(exchange, 999)).IsNull();

        var line = reader.ReadAnalyticCurve(41);
        var cone = (ConeSurface3d)reader.ReadAnalyticSurface(40);
        var end = line.Evaluate(1);
        var top = cone.Evaluate(0, 25.4);
        await Assert.That(cone.HalfAngleRadians).IsEqualTo(Math.PI / 4);
        await Assert.That(cone.RadiusAtOrigin).IsEqualTo(25.4);
        await Compare([.. Coordinates(end), .. Coordinates(top)], rust["imperial"], "imperial geometry");
        await Compare(Coordinates(end), [76.2, 0, 0], "converted line endpoint");
        await Compare(Coordinates(top), [50.8, 0, 25.4], "converted cone section");

        var frame2d = reader.ReadFrame(25);
        await Assert.That(frame2d.Origin).IsEqualTo(new Point3d(2 * 25.4, 3 * 25.4, 0));
        await Assert.That(frame2d.XAxis).IsEqualTo(new Vector3d(0, 1, 0));
    }

    [Test]
    public async Task Should_orthogonalize_placements_and_preserve_axes_through_the_record()
    {
        var reader = new StepGeometryReader(ReadExchange(), 10);
        var rust = await ReadRust();
        foreach (var id in new ulong[] { 23, 24, 25, 47 })
        {
            var frame = reader.ReadFrame(id);
            var restored = FrameConverter.ToKernel(FrameConverter.ToRecord(frame));
            await Assert.That(restored).IsEqualTo(frame);
            await Assert.That(restored.ToLocal(restored.ToWorld(new Point3d(1, 2, 3)))).IsEqualTo(new Point3d(1, 2, 3));
            await Compare([.. Coordinates(frame.Origin), .. Coordinates(frame.XAxis), .. Coordinates(frame.ZAxis)],
                rust[$"frame-{id}"], $"frame #{id}");
        }
        await Assert.That(reader.ReadPoint(52)).IsEqualTo(new Point3d(1, 0, 0));
        var axis = reader.ReadAxis(46);
        await Assert.That(axis.Origin).IsEqualTo(new Point3d(1, 2, 3));
        await Assert.That(axis.Direction).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(axis.Evaluate(2)).IsEqualTo(new Point3d(1, 2, 5));
    }

    [Test]
    public async Task Should_match_solidcore_line_and_conic_parameterizations()
    {
        var reader = new StepGeometryReader(ReadExchange());
        var rust = await ReadRust();
        for (ulong id = 30; id <= 34; id++)
        {
            var curve = reader.ReadAnalyticCurve(id, new(-3, 3));
            var key = $"curve-{id}";
            var managedType = curve switch
            {
                Line3d => 30UL,
                Circle3d => 31UL,
                Ellipse3d => 32UL,
                Hyperbola3d => 33UL,
                Parabola3d => 34UL,
                _ => 0UL,
            };
            await Assert.That(managedType).IsEqualTo(id);
            await Assert.That(rust[key].Length).IsEqualTo(12);
            for (var i = 0; i < 3; i++)
            {
                var t = rust[key][4 * i];
                var jet = curve.EvaluateJet(t, SplineKnotSide.Right);
                await Compare(Coordinates(jet.Position), rust[key].AsSpan(4 * i + 1, 3).ToArray(), key);
            }
        }
        await Assert.That(reader.ReadAnalyticCurve(30).Evaluate(2)).IsEqualTo(new Point3d(11, 2, 3));
        await Assert.That(reader.ReadAnalyticCurve(34).Evaluate(2)).IsEqualTo(new Point3d(2, 2, 0));
        var h = reader.ReadAnalyticCurve(33).Evaluate(.8);
        await GeometryAssert.Close(h.X * h.X / 4 - h.Y * h.Y / 9, 1, "hyperbola equation");
    }

    [Test]
    public async Task Should_read_analytic_surfaces_and_preserve_their_parameterization_through_records()
    {
        var reader = new StepGeometryReader(ReadExchange());
        var rust = await ReadRust();
        Point3d[] analytic = [new(2, 3, 0), new(0, 5, 7), new(7, 0, 2), new(-3, 0, 0), new(0, 8, 0)];
        for (ulong id = 35; id <= 39; id++)
        {
            var key = $"surface-{id}";
            var surface = reader.ReadAnalyticSurface(id);
            var record = SurfaceConverter.ToRecord(surface);
            var json = JsonSerializer.Serialize(record);
            var restored = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
            await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(restored))).IsEqualTo(json);
            var (u, v) = (rust[key][0], rust[key][1]);
            var (point, du, dv) = restored.EvaluateWithDerivatives(u, v);
            await Compare(Coordinates(point), Coordinates(analytic[id - 35]), key + " analytic");
            await Compare(Coordinates(point), rust[key].AsSpan(2).ToArray(), key + " Rust");
        }
    }

    [Test]
    public async Task Should_refuse_invalid_geometry_and_default_unresolved_unit_conversions()
    {
        var reader = new StepGeometryReader(ReadExchange());
        Action[] cases = [() => reader.ReadDirection(42), () => reader.ReadAnalyticSurface(43),
            () => reader.ReadAnalyticCurve(44), () => reader.ReadAnalyticCurve(45)];
        var rust = (await ReadRust())["geometry-errors"];
        await Assert.That(rust.Length).IsEqualTo(cases.Length);
        for (var i = 0; i < cases.Length; i++)
        {
            await Assert.That(rust[i]).IsEqualTo(1d);
            await Assert.That(cases[i]).Throws<StepGeometryException>();
        }
        var units = StepPart21.Parse("""
            ISO-10303-21;DATA;
            #1=(LENGTH_UNIT()SI_UNIT(.CENTI.,.METRE.));
            #2=(LENGTH_UNIT()CONVERSION_BASED_UNIT('bad',#3));
            #3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2),#2);
            #4=GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#156));
            ENDSEC;END-ISO-10303-21;
            """);
        await Assert.That(StepRepresentationContext.ReadUnit(units, 2)).IsNull();
        await Assert.That(StepRepresentationContext.Read(units, 4).MillimetersPerLengthUnit).IsEqualTo(10d);
    }

    [Test]
    public async Task Should_match_the_pinned_conversion_depth_and_ordered_context_measures()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_unit_context.stp");
        var exchange = StepPart21.Parse(await File.ReadAllTextAsync(path));
        var native = await ReadRust();
        ulong[] unitIds = [1, 2, 3, 4, 5, 11, 13, 17, 19, 21, 23, 999];
        var factors = unitIds.Select(id => StepRepresentationContext.ReadUnit(exchange, id)?.Factor ?? 0).ToArray();
        await Compare(factors, native["unit-conversion-chains"], "unit conversion factors");
        await Assert.That(StepRepresentationContext.ReadUnit(exchange, 3)).IsEqualTo((StepUnitKind.PlaneAngle, 1e-3));
        await Assert.That(StepRepresentationContext.ReadUnit(exchange, 4)).IsEqualTo((StepUnitKind.Other, 1d));
        await Assert.That(StepRepresentationContext.ReadUnit(exchange, 17)).IsEqualTo((StepUnitKind.Length, 2 * (3 * (12 * 25.4))));
        foreach (var id in unitIds.Skip(8))
            await Assert.That(StepRepresentationContext.ReadUnit(exchange, id)).IsNull();

        ulong[] contextIds = [40, 41, 42, 43, 999];
        var contexts = contextIds.Select(id => StepRepresentationContext.Read(exchange, id)).ToArray();
        await Compare(contexts.SelectMany(context => new[] { context.MillimetersPerLengthUnit,
            context.RadiansPerAngleUnit, context.DistanceUncertaintyMillimeters ?? 0 }).ToArray(),
            native["unit-context-order"], "ordered unit and uncertainty lists");
        await Assert.That(contexts[0].DistanceUncertaintyMillimeters).IsEqualTo(.002);
        await Assert.That(contexts[1].DistanceUncertaintyMillimeters).IsEqualTo(1e-4 * (12 * 25.4));
        foreach (var context in contexts.Skip(2))
            await Assert.That(context.DistanceUncertaintyMillimeters).IsNull();
    }

    /// <summary>Uses the representation's length scale when the uncertainty unit cannot be resolved.</summary>
    [Test]
    [Arguments("$")]
    [Arguments("#99999")]
    [Arguments("#142")]
    public async Task File_distance_uncertainty_uses_context_length_for_unreadable_units(string unit)
    {
        var file = await ReadFileWithUncertainties($"""
            #140=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.03),{unit},'','');
            #141=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E300),#143);
            #142=(CONVERSION_BASED_UNIT('OVERFLOW',#141)LENGTH_UNIT()NAMED_UNIT(*));
            #143=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.EXA.,.METRE.));
            """);

        await Assert.That(file.BodyUnits[80].DistanceUncertaintyMillimeters).IsEqualTo(0.03 * 10);
    }

    /// <summary>Uses the representation length factor when a non-length conversion cannot be resolved.</summary>
    [Test]
    public async Task Should_use_context_length_for_an_unresolved_non_length_uncertainty_conversion()
    {
        var file = await ReadFileWithUncertainties("""
            #140=UNCERTAINTY_MEASURE_WITH_UNIT(SOLID_ANGLE_MEASURE(0.03),#142,'','');
            #142=(CONVERSION_BASED_UNIT('UNRESOLVED',#99999)NAMED_UNIT(*)SOLID_ANGLE_UNIT());
            """);

        await Assert.That(file.BodyUnits[80].DistanceUncertaintyMillimeters).IsEqualTo(0.03 * 10);
    }

    /// <summary>Converts explicit femtometre and attometre uncertainties with their own scales.</summary>
    [Test]
    [Arguments("FEMTO", 1e-15)]
    [Arguments("ATTO", 1e-18)]
    public async Task Should_use_the_explicit_si_prefix_for_distance_uncertainty(string prefix, double factor)
    {
        var file = await ReadFileWithUncertainties($"""
            #140=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.03),#141,'','');
            #141=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.{prefix}.,.METRE.));
            """);

        await Assert.That(file.BodyUnits[80].DistanceUncertaintyMillimeters).IsEqualTo(0.03 * (factor * 1000));
    }

    /// <summary>Keeps the prior distance uncertainty when a later measure uses a different dimension.</summary>
    [Test]
    [Arguments("PLANE_ANGLE_MEASURE", "#111")]
    [Arguments("SOLID_ANGLE_MEASURE", "#141")]
    [Arguments("SOLID_ANGLE_MEASURE", "#142")]
    public async Task File_distance_uncertainty_skips_later_non_length_units(string measure, string unit)
    {
        var file = await ReadFileWithUncertainties($"""
            #140=UNCERTAINTY_MEASURE_WITH_UNIT({measure}(0.1),{unit},'','');
            #141=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
            #142=(CONVERSION_BASED_UNIT('SQUARE DEGREE',#143)NAMED_UNIT(*)SOLID_ANGLE_UNIT());
            #143=MEASURE_WITH_UNIT(SOLID_ANGLE_MEASURE(0.00030461741978670857),#141);
            """);

        await Assert.That(file.BodyUnits[80].DistanceUncertaintyMillimeters).IsEqualTo(0.2);
    }

    /// <summary>Clears the prior distance uncertainty when the last applicable product is invalid.</summary>
    [Test]
    [Arguments("0.")]
    [Arguments("-1.E-04")]
    [Arguments("1.E300")]
    public async Task File_distance_uncertainty_clears_prior_value_for_invalid_products(string value)
    {
        var file = await ReadFileWithUncertainties($"""
            #140=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({value}),#141,'','');
            #141=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.EXA.,.METRE.));
            """);

        await Assert.That(file.BodyUnits[80].DistanceUncertaintyMillimeters).IsNull();
    }

    private static async Task<StepTopologyFile> ReadFileWithUncertainties(string additionalEntities)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_file_units_curves.stp");
        var template = await File.ReadAllTextAsync(path);
        var input = template.Replace("/*PRIMARY_CONTEXT*/",
                "GLOBAL_UNIT_ASSIGNED_CONTEXT((#112,#115))GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#116,#140))",
                StringComparison.Ordinal)
            .Replace("/*SECONDARY_CONTEXT*/", "GLOBAL_UNIT_ASSIGNED_CONTEXT((#110,#111))", StringComparison.Ordinal)
            .Replace("#120=SHAPE_REPRESENTATION", $"{additionalEntities}\n#120=SHAPE_REPRESENTATION", StringComparison.Ordinal);
        return new StepGeometryRecordReader(StepPart21.Parse(input)).ReadFileTopology();
    }

    private static StepExchange ReadExchange() =>
        StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_analytic.stp")));

    private static async Task Compare(double[] actual, double[] expected, string description)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(description);
        for (var i = 0; i < actual.Length; i++)
            await GeometryAssert.Close(actual[i], expected[i], $"{description}, value {i}");
    }

    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Coordinates(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_exchange", "TEDTOOLKIT_STEP_EXCHANGE_SOLIDCORE_REFERENCE");
}
