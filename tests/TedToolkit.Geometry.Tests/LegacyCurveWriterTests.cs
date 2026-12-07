using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyCurveWriterTests
{
    /// <summary>Confirms that a rational spline uses the same binary fields as the native writer.</summary>
    [Test]
    public async Task Should_write_the_native_binary_spline_layout()
    {
        var reference = await ReadReference();
        var expected = Bytes(reference, "spline-rational-v36-le");
        var curve = LegacyCurveReader.Read(expected, 36, LegacyDatabaseEncoding.BinaryLittleEndian).Curve;
        var actual = LegacyCurveWriter.Write(curve, 36, LegacyDatabaseEncoding.BinaryLittleEndian);
        await Assert.That(actual.AsSpan().SequenceEqual(expected)).IsTrue();
        await CompareNativeWhenAvailable(curve, actual, 36, LegacyDatabaseEncoding.BinaryLittleEndian, [2, 2.75, 5], jets: true);
    }

    /// <summary>Checks supported numeric encodings, planar splines, and the unbounded line convention.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii, 32)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian, 36)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian, 36)]
    public async Task Should_write_lines_planar_splines_and_cubic_hermite(LegacyDatabaseEncoding encoding, int version)
    {
        var line = new Line3d(new(2, -1, 4), new(.25, .5, -.75));
        var segment = new LineSegment3d(new(2, -1, 4), new(3, 2, -.25));
        var spline = new BSplineCurve2d(2, [new(0, 1), new(2, -1), new(4, 3)], [2, 2, 2, 5, 5, 5]);
        var hermite = new HermiteCurve3d(new(.25, .5, -1), new(1, -2, .5), new(1, 1, 1), new(1, 1, 2));
        await CheckRoundTrip(line, (ulong)version, encoding, [-203, .125, 48], jets: true);
        await CheckRoundTrip(segment, (ulong)version, encoding, [0, .25, 1], jets: true);
        await CheckRoundTrip(spline, (ulong)version, encoding, [2, 2.75, 5], jets: true);
        await CheckRoundTrip(hermite, (ulong)version, encoding, [0, .25, 1], jets: true);
    }

    /// <summary>Retains curves from versions that omit projection auxiliaries and stored skew axes in newer records.</summary>
    [Test]
    [Arguments("parallel-v32-ascii", 32, LegacyDatabaseEncoding.Ascii, true)]
    [Arguments("perspective-v34-le", 34, LegacyDatabaseEncoding.BinaryLittleEndian, false)]
    [Arguments("perspective-v36-ascii", 36, LegacyDatabaseEncoding.Ascii, false)]
    [Arguments("rotation-v36-be", 36, LegacyDatabaseEncoding.BinaryBigEndian, true)]
    public async Task Should_rewrite_existing_projection_definitions(string name, int version, LegacyDatabaseEncoding encoding, bool jets)
    {
        var reference = await ReadReference();
        var (curve, _) = LegacyCurveReader.Read(Bytes(reference, name), (ulong)version, encoding);
        await CheckRoundTrip(curve, (ulong)version, encoding, [-2, .43, 4], jets);
    }

    /// <summary>Checks a trimmed reversed offset's parameter map under another projection, in both projections' original units.</summary>
    [Test]
    public async Task Should_rechart_a_trimmed_reversed_offset_before_writing()
    {
        var spline = new BSplineCurve(2, [new(1, 0, 0), new(2, 1, .25), new(3, 1, 1)], [-2, -2, -2, 4, 4, 4]);
        var offset = new OffsetCurve3d(spline, new(0, 0, 1), .2, new ParameterInterval(-1, 3)).Reverse().Trim(new(-.25, 1.5));
        await Assert.That(offset.SourceInterval).IsNotEqualTo(offset.Domain);
        var projected = new ProjectedCurve3d(offset, PlaneProjection3d.Parallel(new(0, 0, .75), new(0, 0, 1)));
        await CheckRoundTrip(projected, 36, LegacyDatabaseEncoding.BinaryBigEndian, [-.25, .4, 1.5], jets: true);

        var nested = new OffsetCurve3d(offset, new(0, 0, 1), .1).Reverse().Trim(new(0, .75));
        await CheckRoundTrip(nested, 36, LegacyDatabaseEncoding.Ascii, [0, .3, .75], jets: true);
    }

    /// <summary>Checks mixed native curve definitions, composite traversal metadata, and rational controls that contain a zero weight.</summary>
    [Test]
    public async Task Should_write_composites_and_signed_splines()
    {
        var first = new LineSegment3d(new(0, 0, .5), new(1, 0, .5));
        var second = new HermiteCurve3d(new(2, 1, .5), new(-1, -.5, 0), new(1, .25, .5), new(-1, 0, 0));
        var chain = new CompositeCurve3d([new(first, GapToNext: .25), new(second, Reversed: true, GapToNext: .5)], isClosed: true);
        var written = await CheckRoundTrip(chain, 36, LegacyDatabaseEncoding.BinaryBigEndian, [0, .5, 1.25, 2], jets: true);
        var loaded = (CompositeCurve3d)written;
        await Assert.That(loaded.IsClosed).IsTrue();
        await Assert.That(loaded.Segments[1].Reversed).IsTrue();
        await Assert.That(loaded.GetGapBefore(1)).IsEqualTo(.25);

        var signed = new HomogeneousBSplineCurve(2,
            [new(new(-1, -2, -3), -1), new(new(-.5, 0, 0), 0), new(new(-2, -1, -4), -1)], [2, 2, 2, 5, 5, 5]);
        var rational = await CheckRoundTrip(signed, 36, LegacyDatabaseEncoding.BinaryLittleEndian, [2, 3.5, 5], jets: false);
        await Assert.That(((HomogeneousBSplineCurve)rational).ControlPoints[1]).IsEqualTo(signed.ControlPoints[1]);
    }

    /// <summary>Preserves small finite ASCII values and materializes an edited analytic source as an exact spline.</summary>
    [Test]
    public async Task Should_keep_ascii_precision_and_write_edited_hermite_projection()
    {
        var tiny = new BSplineCurve(1, [new(1e-40, 0, 0), new(4e-40, 1e-40, 0)], [0, 0, 1, 1]);
        var roundTrip = await CheckRoundTrip(tiny, 36, LegacyDatabaseEncoding.Ascii, [0, .25, 1], jets: true);
        await Assert.That(roundTrip.Evaluate(0).X).IsEqualTo(1e-40);

        var hermite = new HermiteCurve3d(new(1, 0, 0), new(1, 2, 0), new(2, 1, 1), new(0, 1, 1));
        var projected = new ProjectedCurve3d(hermite, PlaneProjection3d.Parallel(default, new(0, 0, 1)))
            .Extract(new(.25, .75)).Reverse().Reparameterize(new(2, 4));
        await CheckRoundTrip(projected, 36, LegacyDatabaseEncoding.Ascii, [2, 2.8, 4], jets: true);
    }

    /// <summary>Refuses an unavailable projection field and a nested curve beyond the native record depth limit.</summary>
    [Test]
    public async Task Should_reject_unrepresentable_curve_encodings()
    {
        var line = new LineSegment3d(new(1, 2, 3), new(2, 1, 4));
        var perspective = new ProjectedCurve3d(line, PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default));
        var oblique = new ProjectedCurve3d(line, PlaneProjection3d.Parallel(default, new(0, 0, 1), new(1, 0, 1)));
        await Assert.That(() => LegacyCurveWriter.Write(perspective, 34, LegacyDatabaseEncoding.Ascii)).Throws<NotSupportedException>();
        await Assert.That(() => LegacyCurveWriter.Write(oblique, 36, LegacyDatabaseEncoding.Ascii)).Throws<NotSupportedException>();
        ICurve3d nested = line;
        for (var i = 0; i < 32; i++)
            nested = new ProjectedCurve3d(nested, PlaneProjection3d.Parallel(default, new(0, 0, 1)));
        await Assert.That(() => LegacyCurveWriter.Write(nested, 36, LegacyDatabaseEncoding.BinaryLittleEndian))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>A common homogeneous scale avoids the reserved weight without changing the curve.</summary>
    [Test]
    public async Task Should_handle_the_legacy_weight_marker_without_rounding_a_control()
    {
        var controls = new[] { new HomogeneousPoint3d(new(-1, 0, 0), -double.MaxValue),
            new HomogeneousPoint3d(new(-double.MaxValue, 0, 0), -double.MaxValue) };
        var source = new HomogeneousBSplineCurve(1, controls, [0, 0, 1, 1]);
        var bytes = LegacyCurveWriter.Write(source, 36, LegacyDatabaseEncoding.BinaryLittleEndian);
        var (restored, _) = LegacyCurveReader.Read(bytes, 36, LegacyDatabaseEncoding.BinaryLittleEndian);
        var spline = (HomogeneousBSplineCurve)restored;
        await Assert.That(spline.ControlPoints[0].Weight).IsEqualTo(-double.MaxValue / 2);
        await Close(spline.Evaluate(.25).OffsetFrom(source.Evaluate(.25)));
        controls[0] = controls[0] with { Numerator = new(-double.Epsilon, 0, 0) };
        var lossy = new HomogeneousBSplineCurve(1, controls, [0, 0, 1, 1]);
        await Assert.That(() => LegacyCurveWriter.Write(lossy, 36, LegacyDatabaseEncoding.BinaryLittleEndian))
            .Throws<ArithmeticException>();
    }

    private static async Task<ICurve3d> CheckRoundTrip(ICurve3d source, ulong version, LegacyDatabaseEncoding encoding,
        double[] parameters, bool jets)
    {
        var bytes = LegacyCurveWriter.Write(source, version, encoding);
        var (actual, used) = LegacyCurveReader.Read(bytes, version, encoding);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(actual.DomainStart).IsEqualTo(source.DomainStart);
        await Assert.That(actual.DomainEnd).IsEqualTo(source.DomainEnd);
        foreach (var t in parameters)
        {
            await Close(actual.Evaluate(t).OffsetFrom(source.Evaluate(t)));
            var expectedJet = source.EvaluateJet(t, SplineKnotSide.Right);
            var actualJet = actual.EvaluateJet(t, SplineKnotSide.Right);
            await Close(actualJet.Position.OffsetFrom(expectedJet.Position));
            await Close(actualJet.FirstDerivative.Subtract(expectedJet.FirstDerivative));
            await Close(actualJet.SecondDerivative.Subtract(expectedJet.SecondDerivative));
        }
        await CompareNativeWhenAvailable(source, bytes, version, encoding, parameters, jets);
        return actual;
    }

    private static async Task CompareNativeWhenAvailable(ICurve3d source, byte[] bytes, ulong version, LegacyDatabaseEncoding encoding,
        double[] parameters, bool jets)
    {
        var values = await LegacyNativeProbe.Evaluate("legacy-curve-probe", bytes, version, (int)encoding, jets, parameters);
        if (values is null)
            return;
        await Assert.That(values.Length).IsEqualTo(3 + parameters.Length * (jets ? 9 : 3));
        await Assert.That(values[0]).IsEqualTo(bytes.Length);
        var domain = source is Line3d ? ParameterInterval.Unbounded : new ParameterInterval(source.DomainStart, source.DomainEnd);
        await Assert.That(values[1]).IsEqualTo(domain.Min);
        await Assert.That(values[2]).IsEqualTo(domain.Max);
        var offset = 3;
        foreach (var parameter in parameters)
        {
            await Close(ReadVector().Subtract(source.Evaluate(parameter).OffsetFrom(default)));
            if (jets)
            {
                var jet = source.EvaluateJet(parameter, SplineKnotSide.Right);
                await Close(ReadVector().Subtract(jet.FirstDerivative));
                await Close(ReadVector().Subtract(jet.SecondDerivative));
            }
        }

        Vector3d ReadVector()
        {
            var vector = new Vector3d(values[offset], values[offset + 1], values[offset + 2]);
            offset += 3;
            return vector;
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("legacy_curve", "TEDTOOLKIT_LEGACY_CURVE_REFERENCE");

    private static byte[] Bytes(IReadOnlyDictionary<string, double[]> reference, string name) =>
        Array.ConvertAll(reference[$"data-{name}"], value => checked((byte)value));

    private static async Task Close(Vector3d difference) =>
        await Assert.That(difference.Length).IsEqualTo(0).Within(5e-11);
}
