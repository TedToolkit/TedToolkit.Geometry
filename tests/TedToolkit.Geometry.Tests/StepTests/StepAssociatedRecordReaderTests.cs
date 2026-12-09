using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepAssociatedRecordReaderTests
{
    [Test]
    public async Task Parameter_curve_associations_keep_authored_order_and_scale_each_chart()
    {
        var (reader, convert) = ReadExchange("step_pcurves");
        var native = await ReadNative("step_pcurves", "TEDTOOLKIT_STEP_PCURVES_SOLIDCORE_REFERENCE");
        foreach (var (id, spatialId) in new (ulong, ulong)[] { (31, 13), (58, 53), (59, 53), (60, 53) })
        {
            var association = reader.ReadSurfaceCurve(id);
            await Assert.That(association.SpatialCurveId).IsEqualTo(spatialId);
            await Compare([(int)association.Kind, (int)association.Preference,
                .. association.Associations.Select(static item => item is StepSurfaceAssociationRecord.ParameterCurve ? 1d : 0d)],
                native[$"authored-associations-{id}"], $"association #{id}");
        }
        var seam = reader.ReadSurfaceCurve(31);
        await Assert.That(seam.Associations.SequenceEqual(new StepSurfaceAssociationRecord[]
        {
            new StepSurfaceAssociationRecord.ParameterCurve(reader.ReadParameterCurve(26)),
            new StepSurfaceAssociationRecord.ParameterCurve(reader.ReadParameterCurve(30)),
        })).IsTrue();
        var intersection = reader.ReadSurfaceCurve(59);
        await Assert.That(intersection.Associations.SequenceEqual(new StepSurfaceAssociationRecord[]
        {
            new StepSurfaceAssociationRecord.Surface(51), new StepSurfaceAssociationRecord.Surface(8),
        })).IsTrue();

        foreach (var (id, curveId, surfaceId) in new (ulong, ulong, ulong)[]
        {
            (26, 23, 10), (30, 28, 10), (45, 43, 10), (46, 43, 7),
            (47, 43, 8), (48, 43, 75), (50, 43, 49),
        })
        {
            var parameter = reader.ReadParameterCurve(id);
            await Assert.That(parameter.CurveId).IsEqualTo(curveId);
            await Assert.That(parameter.SurfaceId).IsEqualTo(surfaceId);
            var line = Line(reader, parameter);
            await Compare([.. Coordinates(line.Origin), .. Vector(line.Vector)], native[$"authored-chart-line-{id}"], $"chart line #{id}");
        }
        var cylinder = Line(reader, reader.ReadParameterCurve(45));
        var plane = Line(reader, reader.ReadParameterCurve(46));
        var trimmed = Line(reader, reader.ReadParameterCurve(50));
        await Compare([
            ReferenceEquals(convert.ReadParameterCurve(26).Surface, convert.ReadParameterCurve(30).Surface) ? 1 : 0,
            ReferenceEquals(cylinder, trimmed) ? 1 : 0,
            ReferenceEquals(cylinder, plane) ? 1 : 0,
        ], native["authored-association-sharing"], "shared associations");
    }

    [Test]
    public async Task Malformed_parameter_definitions_and_recursive_geometry_are_refused()
    {
        var (reader, convert) = ReadExchange("step_pcurves");
        var native = await ReadNative("step_pcurves", "TEDTOOLKIT_STEP_PCURVES_SOLIDCORE_REFERENCE");
        await Compare([1, 1, 1, 1, 1, 1, 1, 1], native["authored-association-errors"], "association refusals");
        foreach (var id in new ulong[] { 87, 88, 89 })
            await Assert.That(() => reader.ReadParameterCurve(id)).Throws<StepGeometryDataException>();
        await Assert.That(() => reader.ReadSurfaceCurve(90)).Throws<StepGeometryDataException>();
        await Assert.That(() => convert.ReadCurve(91)).Throws<StepGeometryException>();
        await Assert.That(() => convert.ReadParameterCurve(84)).Throws<NotSupportedException>();
        await Assert.That(() => convert.ReadParameterCurve(97)).Throws<StepGeometryException>();
        await Assert.That(() => convert.ReadParameterCurve(132)).Throws<StepGeometryException>();
    }

    /// <summary>Verifies that a direct surface association requires a supported surface chart.</summary>
    [Test]
    public async Task Should_refuse_a_point_as_a_direct_surface_association()
    {
        var file = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_pcurves.stp"));
        var reader = new StepGeometryRecordReader(StepPart21.Parse(file));
        var association = reader.ReadSurfaceCurve(59);
        await Assert.That(association.Associations.SequenceEqual(new StepSurfaceAssociationRecord[]
        {
            new StepSurfaceAssociationRecord.Surface(51), new StepSurfaceAssociationRecord.Surface(8),
        })).IsTrue();

        // Keep the same spatial curve and second surface, with an existing point in the first slot.
        var malformed = file.Replace(
            "#59=INTERSECTION_CURVE('',#53,(#51,#8),.PCURVE_S2.);",
            "#59=INTERSECTION_CURVE('',#53,(#11,#8),.PCURVE_S2.);", StringComparison.Ordinal);
        var invalid = new StepGeometryRecordReader(StepPart21.Parse(malformed));
        await Assert.That(() => invalid.ReadSurfaceCurve(59)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Sweep_definitions_preserve_profile_references_vector_magnitude_and_optional_axis()
    {
        var (reader, convert) = ReadExchange("step_sweeps");
        var native = await ReadNative("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
        foreach (var (id, profileId) in new (ulong, ulong)[] { (10, 8), (18, 16), (97, 16), (99, 16) })
        {
            var revolution = reader.ReadRevolution(id);
            await Assert.That(revolution.ProfileId).IsEqualTo(profileId);
            await Compare([.. Coordinates(revolution.Axis.Origin), revolution.Axis.Direction.HasValue ? 1 : 0,
                .. Coordinates(revolution.Axis.Direction.GetValueOrDefault())], native[$"authored-revolution-{id}"], $"revolution #{id}");
        }
        foreach (var (id, profileId) in new (ulong, ulong)[] { (13, 11), (19, 16), (21, 70), (57, 11) })
        {
            var extrusion = reader.ReadExtrusion(id);
            await Assert.That(extrusion.ProfileId).IsEqualTo(profileId);
            await Compare(Vector(extrusion.Vector), native[$"authored-extrusion-{id}"], $"extrusion #{id}");
        }
        var nonunit = (PlacedRevolutionSurface3d)convert.ReadSurface(97);
        var omitted = (PlacedRevolutionSurface3d)convert.ReadSurface(99);
        await Assert.That(nonunit.AxisDirection).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(omitted.AxisDirection).IsEqualTo(nonunit.AxisDirection);
        await Assert.That(omitted.Evaluate(.3, .8)).IsEqualTo(nonunit.Evaluate(.3, .8));
        var translated = (LinearExtrusionSurface3d)convert.ReadSurface(57);
        await Assert.That(translated.TranslationPerUnit).IsEqualTo(new Vector3d(0, 0, .25 * reader.MillimetersPerLengthUnit));
    }

    [Test]
    public async Task Offset_definitions_retain_signed_lengths_logicals_and_raw_direction_ratios()
    {
        var (reader, convert) = ReadExchange("step_sweeps");
        var native = await ReadNative("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
        foreach (var (id, basisId) in new (ulong, ulong)[]
        {
            (30, 25), (31, 25), (32, 31), (33, 20), (34, 25), (35, 34), (36, 75), (37, 26), (38, 19), (39, 10),
        })
        {
            var offset = reader.ReadOffsetSurface(id);
            await Assert.That(offset.BasisId).IsEqualTo(basisId);
            await Compare([offset.Distance, Flag(offset.SelfIntersecting)], native[$"authored-offset-surface-{id}"], $"surface offset #{id}");
        }
        foreach (var (id, basisId) in new (ulong, ulong)[] { (41, 40), (43, 42), (44, 42), (45, 42), (55, 40) })
        {
            var offset = reader.ReadOffsetCurve(id);
            await Assert.That(offset.BasisId).IsEqualTo(basisId);
            await Compare([offset.Distance, Flag(offset.SelfIntersecting), .. Coordinates(offset.ReferenceDirection)],
                native[$"authored-offset-curve-{id}"], $"curve offset #{id}");
        }
        var evaluated = (StepOffsetCurve)convert.ReadCurve(55);
        await Assert.That(evaluated.ReferenceDirection).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(evaluated.SelfIntersects).IsNull();
        var point = evaluated.Evaluate(0);
        await Compare([point.X, point.Y, point.Z], [(10 - .6) * reader.MillimetersPerLengthUnit, 0, 0], "signed circle offset");
        await Compare([1, 1, 1, 1, 1, 1, 1], native["authored-sweep-errors"], "sweep refusals");
        await Assert.That(() => reader.ReadOffsetCurve(46)).Throws<StepGeometryDataException>();
        await Assert.That(() => reader.ReadOffsetCurve(47)).Throws<StepGeometryDataException>();
        await Assert.That(() => reader.ReadRevolution(50)).Throws<StepGeometryDataException>();
        await Assert.That(() => reader.ReadExtrusion(51)).Throws<StepGeometryDataException>();
        await Assert.That(() => convert.ReadSurface(52)).Throws<StepGeometryException>();
        await Assert.That(() => convert.ReadCurve(53)).Throws<StepGeometryException>();
        await Assert.That(() => reader.ReadOffsetSurface(54)).Throws<StepGeometryDataException>();
    }

    private static (StepGeometryRecordReader Record, StepGeometryReader Convert) ReadExchange(string fixture)
    {
        var exchange = StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", $"{fixture}.stp")));
        var convert = new StepGeometryReader(exchange, 120);
        return (new(exchange, convert.Context.MillimetersPerLengthUnit, convert.Context.RadiansPerAngleUnit), convert);
    }

    private static StepAnalyticCurveRecord.Line Line(StepGeometryRecordReader reader, StepParameterCurveRecord record) =>
        (StepAnalyticCurveRecord.Line)reader.ReadAnalyticCurve(record.CurveId, record.ParameterUnits);

    private static double[] Coordinates(Coordinate3 value) => [value.X, value.Y, value.Z];

    private static double[] Vector(StepVectorRecord vector) =>
        [.. Coordinates(vector.Orientation), vector.Magnitude, .. Coordinates(vector.Scale)];

    private static int Flag(StepLogical value) => value switch { StepLogical.True => 1, StepLogical.False => 0, _ => -1 };

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative(string fixture, string referenceVariable) =>
        SolidCoreReference.ReadObservations(fixture, referenceVariable);

    private static async Task Compare(double[] actual, double[] expected, string subject)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(subject);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-14 * Math.Max(1e-20, Math.Abs(expected[i])))
                .Because($"{subject}, value {i}");
    }
}
