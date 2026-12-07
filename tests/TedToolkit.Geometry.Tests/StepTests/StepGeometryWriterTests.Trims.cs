using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepGeometryWriterTests
{
    [Test]
    [Arguments(30)]
    [Arguments(31)]
    [Arguments(32)]
    [Arguments(33)]
    [Arguments(34)]
    [Arguments(35)]
    [Arguments(36)]
    [Arguments(37)]
    [Arguments(38)]
    [Arguments(39)]
    public async Task Should_write_both_trim_selections_in_the_output_units(int sourceId)
    {
        var input = Fixture("step_splines", 103);
        var source = (StepTrimmedCurve)input.ReadCurve((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddCurve(source);
        var restored = (StepTrimmedCurve)new StepGeometryReader(Parse(data)).ReadCurve(id);
        await Assert.That(restored.Trim1.SequenceEqual(source.Trim1)).IsTrue();
        await Assert.That(restored.Trim2.SequenceEqual(source.Trim2)).IsTrue();
        await Assert.That(restored.Interval).IsEqualTo(source.Interval);
        await Assert.That(restored.SenseAgreement).IsEqualTo(source.SenseAgreement);
        await Assert.That(restored.Preference).IsEqualTo(source.Preference);
        var rust = await ReadRust("step_splines", "TEDTOOLKIT_STEP_SPLINES_SOLIDCORE_REFERENCE");
        var metadata = new List<double> { restored.SenseAgreement ? 1 : 0, (double)restored.Preference, restored.Trim1.Length, restored.Trim2.Length };
        foreach (var trim in restored.Trim1.Concat(restored.Trim2))
        {
            if (trim is StepTrimSelection.Cartesian cartesian)
                metadata.AddRange([0, cartesian.Point.X, cartesian.Point.Y, cartesian.Point.Z]);
            else if (trim is StepTrimSelection.Parameter parameter)
                metadata.AddRange([1, parameter.Value]);
        }
        var referenceMetadata = rust[$"written-trim-data-{sourceId}"];
        if (sourceId == 34)
        {
            // The pinned writer still has the file angles on this nested trim.
            await Assert.That(referenceMetadata[5]).IsEqualTo(60d);
            await Assert.That(referenceMetadata[7]).IsEqualTo(30d);
            referenceMetadata = (double[])referenceMetadata.Clone();
            referenceMetadata[5] *= input.Context.RadiansPerAngleUnit;
            referenceMetadata[7] *= input.Context.RadiansPerAngleUnit;
        }
        await CompareMetadata(metadata, referenceMetadata);

        var samples = rust[$"written-trim-{sourceId}"];
        for (var i = 0; i < samples.Length / 4; i++)
        {
            var parameter = restored.Interval.Evaluate(i / 2d);
            var jet = restored.EvaluateJet(parameter, EndSide(restored, parameter));
            await Near(jet.Position.OffsetFrom(default), VectorAt(samples, 4 * i + 1));
            await Near(jet.FirstDerivative, source.EvaluateJet(parameter, EndSide(source, parameter)).FirstDerivative);
        }
    }

    [Test]
    [Arguments(50)]
    [Arguments(51)]
    [Arguments(52)]
    public async Task Should_write_rectangular_trims_with_their_nested_basis_and_sense(int sourceId)
    {
        var source = (StepRectangularTrimmedSurface)Fixture("step_splines", 103).ReadSurface((ulong)sourceId);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var basis = writer.AddSurface(source.Basis);
        var id = writer.AddSurface(source);
        var exchange = Parse(data);
        await Assert.That(exchange.Entities[id].Parameters[1]).IsEqualTo(new StepParameter.Reference(basis));
        var reader = new StepGeometryReader(exchange);
        var restored = (StepRectangularTrimmedSurface)reader.ReadSurface(id);
        await Assert.That(ReferenceEquals(restored.Basis, reader.ReadSurface(basis))).IsTrue();
        await Assert.That(restored.FirstCorner).IsEqualTo(source.FirstCorner);
        await Assert.That(restored.SecondCorner).IsEqualTo(source.SecondCorner);
        await Assert.That(restored.USense).IsEqualTo(source.USense);
        await Assert.That(restored.VSense).IsEqualTo(source.VSense);
        var native = await ReadRust("step_splines", "TEDTOOLKIT_STEP_SPLINES_SOLIDCORE_REFERENCE");
        await CompareMetadata([restored.FirstCorner.X, restored.FirstCorner.Y, restored.SecondCorner.X, restored.SecondCorner.Y,
            restored.USense ? 1 : 0, restored.VSense ? 1 : 0], native[$"written-rectangle-data-{sourceId}"]);
        await CompareSurface(source, restored, native[$"written-rectangle-{sourceId}"]);
    }

    /// <summary>Translates a rectangular trim's authored corners with its revolution without changing its senses.</summary>
    [Test]
    public async Task Should_write_rectangular_trims_through_an_ellipse_profile_translation()
    {
        var surface = RecordedMinorFirstRevolution();
        var source = new StepRectangularTrimmedSurface(surface, new(.25, 1.75), new(1.25, .25), uSense: true, vSense: false);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var id = writer.AddSurface(source, out var map);
        var reader = new StepGeometryReader(Parse(data));
        var restored = (StepRectangularTrimmedSurface)reader.ReadSurface(id);
        await Assert.That(restored.FirstCorner).IsEqualTo(map.Map(source.FirstCorner));
        await Assert.That(restored.SecondCorner).IsEqualTo(map.Map(source.SecondCorner));
        await Assert.That(restored.USense).IsEqualTo(source.USense);
        await Assert.That(restored.VSense).IsEqualTo(source.VSense);
        for (var i = 0; i <= 16; i++)
        {
            var q = new Point2d(double.Lerp(source.FirstCorner.X, source.SecondCorner.X, i / 16d),
                double.Lerp(source.FirstCorner.Y, source.SecondCorner.Y, i / 16d));
            var uv = map.Map(q);
            await Near(restored.Evaluate(uv.X, uv.Y).OffsetFrom(source.Evaluate(q.X, q.Y)), default);
        }
    }

    /// <summary>Refuses a rectangular trim whose revolution changes the chart directions.</summary>
    [Test]
    public async Task Should_refuse_a_rectangular_trim_for_a_reordered_revolution_chart()
    {
        var surface = RecordedMinorFirstRevolution(profileFirst: true);
        var trim = new StepRectangularTrimmedSurface(surface, new(.25, .25), new(1.25, 1.75), uSense: true, vSense: true);
        var writer = new StepGeometryWriter(new StepPart21Writer());
        Action write = () => writer.AddSurface(trim);
        await Assert.That(write).Throws<NotSupportedException>().WithMessageMatching("*change of STEP surface coordinates*");
    }

    internal static PlacedRevolutionSurface3d RecordedMinorFirstRevolution(bool profileFirst = false)
    {
        var ellipse = (Ellipse3d)Fixture("step_faceted").ReadCurve(952);
        if (!Frame3d.TryCreate(ellipse.Center, ellipse.Frame.YAxis.Scale(-1), ellipse.Frame.XAxis, out var frame))
            throw new InvalidOperationException("The archived ellipse cannot define the rotated profile frame.");
        return new(new Ellipse3d(frame, ellipse.YRadius, ellipse.XRadius), default, new(0, 0, 1),
            Transform3d.Identity, profileFirst);
    }

    [Test]
    [Arguments(30)]
    [Arguments(31)]
    [Arguments(32)]
    [Arguments(33)]
    [Arguments(34)]
    [Arguments(35)]
    [Arguments(36)]
    [Arguments(37)]
    [Arguments(38)]
    [Arguments(39)]
    public async Task Should_write_signed_surface_offsets_and_all_three_logical_values(int sourceId)
    {
        var source = (StepOffsetSurface)Fixture("step_sweeps").ReadSurface((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddSurface(source);
        var restored = (StepOffsetSurface)new StepGeometryReader(Parse(data)).ReadSurface(id);
        await Assert.That(restored.Basis.GetType()).IsEqualTo(source.Basis.GetType());
        await Assert.That(restored.Distance).IsEqualTo(source.Distance);
        await Assert.That(restored.SelfIntersects).IsEqualTo(source.SelfIntersects);
        var rust = await ReadRust("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
        await CompareMetadata([restored.Distance, Logical(restored.SelfIntersects)], rust[$"written-surface-data-{sourceId}"]);
        if (rust.TryGetValue($"written-surface-{sourceId}", out var samples))
            await CompareSurface(source, restored, samples);
        else if (sourceId == 35)
        {
            Action readNormal = () => restored.EvaluateWithDerivatives(0, 1);
            await Assert.That(readNormal).Throws<ArithmeticException>();
        }
        else
            await Near(restored.Evaluate(.5, 2).OffsetFrom(source.Evaluate(.5, 2)), default);

    }

    [Test]
    [Arguments(41)]
    [Arguments(43)]
    [Arguments(45)]
    public async Task Should_write_the_authored_offset_curve_definition(int sourceId)
    {
        var source = (StepOffsetCurve)Fixture("step_sweeps").ReadCurve((ulong)sourceId);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var originalBasis = writer.AddCurve(source.Basis);
        var id = writer.AddCurve(source);
        var exchange = Parse(data);
        await Assert.That(exchange.Entities[id].Parameters[1]).IsEqualTo(new StepParameter.Reference(originalBasis));
        var restored = (StepOffsetCurve)new StepGeometryReader(exchange).ReadCurve(id);
        var rust = await ReadRust("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
        var reference = restored.ReferenceDirection;
        await CompareMetadata([restored.Distance, Logical(restored.SelfIntersects), reference.X, reference.Y, reference.Z],
            rust[$"written-curve-data-{sourceId}"][..5]);
        await Near(restored.Evaluate(.5).OffsetFrom(source.Evaluate(.5)), default);

    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_the_kernel_offset_side_and_direct_the_trim_after_offsetting(bool reversed)
    {
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var source = new OffsetCurve3d(new LineSegment3d(new(1, 2, 0), new(9, 2, 0)), new(0, 0, 1), 3, new ParameterInterval(.2, .8));
        if (reversed)
            source = source.Reverse();
        var id = writer.AddCurve(source);
        var surfaceId = writer.AddSurface(new OffsetSurface3d(new CylinderSurface3d(Frame3d.Identity, 5), -2));
        var reader = new StepGeometryReader(Parse(data));
        var restored = (StepTrimmedCurve)reader.ReadCurve(id);
        await Assert.That(restored.SenseAgreement).IsEqualTo(!reversed);
        await Assert.That(restored.Interval).IsEqualTo(source.Domain);
        await Assert.That(restored.Basis).IsTypeOf<StepOffsetCurve>();
        await Assert.That(((StepOffsetCurve)restored.Basis).SelfIntersects).IsNull();
        foreach (var t in new[] { .2, .37, .8 })
        {
            await Near(restored.Evaluate(t).OffsetFrom(source.Evaluate(t)), default);
            await Near(restored.EvaluateJet(t, EndSide(restored, t)).FirstDerivative, new(reversed ? -8 : 8, 0, 0));
        }
        await Near(restored.Evaluate(.37).OffsetFrom(default), new(reversed ? 6.04 : 3.96, -1, 0));
        var surface = (StepOffsetSurface)reader.ReadSurface(surfaceId);
        await Assert.That(surface.SelfIntersects).IsNull();
        await Near(surface.Evaluate(0, 1).OffsetFrom(default), new(3, 0, 1));
    }

    [Test]
    public async Task Should_refuse_excessive_nesting_and_a_shifted_offset_parameter_map()
    {
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        ISurface3d basis = new CylinderSurface3d(Frame3d.Identity, 5);
        for (var i = 0; i <= StepGeometryReader.MaxGeometryDepth; i++)
            basis = new OffsetSurface3d(basis, 1);
        var source = new OffsetCurve3d(new LineSegment3d(new(0, 0, 0), new(2, 0, 0)), new(0, 0, 1), 1)
            .Reverse().Trim(new(.1, .2));
        Action writeDeep = () => writer.AddSurface(basis);
        Action writeShifted = () => writer.AddCurve(source);
        await Assert.That(writeDeep).Throws<NotSupportedException>();
        await Assert.That(writeShifted).Throws<NotSupportedException>();
        await Assert.That(data.Count).IsEqualTo(0);
    }

    private static double Logical(bool? flag) => flag.HasValue ? flag.Value ? 1 : 0 : -1;

    private static async Task CompareMetadata(IReadOnlyList<double> actual, double[] expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-12);
    }
}
