using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyConicTests
{
    private const int HeaderSize = 9;
    private const int SampleSize = 20;
    private const int BinaryInsideOutOffset = 120;
    private const int BinaryPolarInitializedOffset = 124;

    /// <summary>Checks native archive bytes and both parameterizations through two read and write directions.</summary>
    [Test]
    [Arguments("circle-ascii-v36")]
    [Arguments("ellipse-reversed-le-v36")]
    [Arguments("ellipse-projected-be-v36")]
    [Arguments("ellipse-planar-ascii-v36")]
    [Arguments("hyperbola-be-v36")]
    [Arguments("parabola-ascii-v32")]
    public async Task Should_preserve_an_archived_conics_two_charts(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("legacy_conic", "TEDTOOLKIT_LEGACY_CONIC_REFERENCE");
        var observed = reference[name];
        var encoding = (LegacyDatabaseEncoding)observed[0];
        var version = (ulong)observed[1];
        var bytes = Array.ConvertAll(reference[$"data-{name}"], value => checked((byte)value));
        var (curve, consumed) = LegacyCurveReader.Read([.. bytes, 0, 0], version, encoding);
        var source = (LegacyConicCurve)curve;
        await Assert.That(consumed).IsEqualTo(bytes.Length);
        await CheckHeader(source, consumed, observed, 2);

        var output = LegacyCurveWriter.Write(source, version, encoding);
        var (restored, written) = LegacyCurveReader.Read(output, version, encoding);
        var copy = (LegacyConicCurve)restored;
        await Assert.That(written).IsEqualTo(output.Length);
        await CheckHeader(copy, bytes.Length, observed, 2);
        if (source.PolarConversion is { } polar)
        {
            var kept = copy.PolarConversion!;
            await Assert.That(kept.IsInitialized).IsEqualTo(polar.IsInitialized);
            await Assert.That(kept.Knots.SequenceEqual(polar.Knots)).IsTrue();
            await Assert.That(kept.AnglesDegrees.SequenceEqual(polar.AnglesDegrees)).IsTrue();
            await Assert.That(kept.ExactSpans.SequenceEqual(polar.ExactSpans)).IsTrue();
        }

        var sampleCount = (observed.Length - 2 - HeaderSize) / (SampleSize + 2);
        var uv = new double[2 * sampleCount];
        for (int i = 2 + HeaderSize, j = 0; i < observed.Length; i += SampleSize + 2, j += 2)
        {
            uv[j] = observed[i];
            uv[j + 1] = observed[i + 1];
            await CheckSample(source, uv[j], uv[j + 1], observed, i + 2);
            await CheckSample(copy, uv[j], uv[j + 1], observed, i + 2);
        }
        await CheckNativeReadback(copy, output, version, encoding, uv);
    }

    /// <summary>Matches the saved native ellipse's byte-swapped scalar and array flag fields.</summary>
    [Test]
    public async Task Should_write_ellipse_flags_in_their_native_byte_order()
    {
        const string name = "ellipse-projected-be-v36";
        const int exactSpanOffset = 236;
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryBigEndian;
        const ulong version = 36;
        var reference = await SolidCoreReference.ReadObservations("legacy_conic", "TEDTOOLKIT_LEGACY_CONIC_REFERENCE");
        var archived = Array.ConvertAll(reference[$"data-{name}"], value => checked((byte)value));
        var (curve, _) = LegacyCurveReader.Read(archived, version, encoding);
        var output = LegacyCurveWriter.Write(curve, version, encoding);

        await Assert.That(archived.AsSpan(BinaryPolarInitializedOffset, sizeof(int)).SequenceEqual(BitConverter.GetBytes(1))).IsTrue();
        await Assert.That(output.AsSpan(BinaryInsideOutOffset, 2 * sizeof(int))
            .SequenceEqual(archived.AsSpan(BinaryInsideOutOffset, 2 * sizeof(int)))).IsTrue();
        await Assert.That(output.AsSpan(exactSpanOffset, 4 * sizeof(int))
            .SequenceEqual(archived.AsSpan(exactSpanOffset, 4 * sizeof(int)))).IsTrue();
    }

    /// <summary>Exports authored managed conics with a usable spline and verifies the resulting polar parameters.</summary>
    [Test]
    [Arguments(LegacyConicKind.Circle, LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyConicKind.Ellipse, LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(LegacyConicKind.Ellipse, LegacyDatabaseEncoding.BinaryBigEndian)]
    [Arguments(LegacyConicKind.Hyperbola, LegacyDatabaseEncoding.BinaryBigEndian)]
    [Arguments(LegacyConicKind.Hyperbola, LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyConicKind.Parabola, LegacyDatabaseEncoding.Ascii)]
    public async Task Should_export_a_managed_conic(LegacyConicKind kind, LegacyDatabaseEncoding encoding)
    {
        await Assert.That(Frame3d.TryCreate(new(.5, -1, 2), new(0, 1, 0), new(0, 0, 1), out var frame)).IsTrue();
        ICurve3d authored = kind switch
        {
            LegacyConicKind.Circle => new Circle3d(frame, 3),
            LegacyConicKind.Ellipse => new EllipticalArc3d(new(frame, 2.75, 1.375), 1.1, -1.8),
            LegacyConicKind.Hyperbola => new Hyperbola3d(frame, 2.25, 1.125, new(-1, 1.5)),
            _ => new Parabola3d(frame, .375, new(-1, 2)),
        };
        var bytes = LegacyCurveWriter.Write(authored, 36, encoding);
        var (curve, used) = LegacyCurveReader.Read(bytes, 36, encoding);
        await Assert.That(used).IsEqualTo(bytes.Length);
        var conic = (LegacyConicCurve)curve;
        await Assert.That(conic.Kind).IsEqualTo(kind);
        await Assert.That(conic.IsSplineReversed).IsEqualTo(kind == LegacyConicKind.Ellipse);
        if (kind == LegacyConicKind.Ellipse && encoding == LegacyDatabaseEncoding.BinaryBigEndian)
        {
            await Assert.That(bytes.AsSpan(BinaryInsideOutOffset, sizeof(int)).SequenceEqual(BitConverter.GetBytes(1))).IsTrue();
            await Assert.That(bytes.AsSpan(BinaryPolarInitializedOffset, sizeof(int)).SequenceEqual(BitConverter.GetBytes(1))).IsTrue();
        }

        var parameters = new double[8];
        double[] fractions = [0, .27, .614, 1];
        for (var i = 0; i < fractions.Length; i++)
        {
            var fraction = fractions[i];
            var step = conic.StepDomain.Evaluate(fraction);
            var expected = kind switch
            {
                LegacyConicKind.Circle => authored.Evaluate(step * (Math.PI / 180)),
                LegacyConicKind.Ellipse => authored.Evaluate(1 - fraction),
                _ => authored.Evaluate(step),
            };
            await Close(conic.EvaluateStep(step).Position.OffsetFrom(expected));
            var t = conic.DomainStart + (conic.DomainEnd - conic.DomainStart) * fraction;
            if (kind is LegacyConicKind.Circle or LegacyConicKind.Ellipse)
            {
                await Assert.That(conic.TryToSplineParameter(step, out t)).IsTrue();
                await Close(conic.Evaluate(t).OffsetFrom(expected));
            }
            parameters[2 * i] = t;
            parameters[2 * i + 1] = step;
        }
        await CheckNativeReadback(conic, bytes, 36, encoding, parameters);
    }

    private static async Task CheckNativeReadback(LegacyConicCurve curve, byte[] bytes, ulong version,
        LegacyDatabaseEncoding encoding, double[] parameters)
    {
        var native = await LegacyNativeProbe.Evaluate("legacy-conic-probe", bytes, version, (int)encoding, jets: true, parameters);
        if (native is null)
            return;
        await Assert.That(native.Length).IsEqualTo(HeaderSize + parameters.Length / 2 * SampleSize);
        await CheckHeader(curve, bytes.Length, native, 0);
        for (int i = 0, offset = HeaderSize; i < parameters.Length; i += 2, offset += SampleSize)
            await CheckSample(curve, parameters[i], parameters[i + 1], native, offset);
    }

    private static async Task CheckHeader(LegacyConicCurve curve, int consumed, double[] values, int at)
    {
        await Assert.That(values[at]).IsEqualTo(consumed);
        await Assert.That(curve.DomainStart).IsEqualTo(values[at + 1]).Within(1e-12);
        await Assert.That(curve.DomainEnd).IsEqualTo(values[at + 2]).Within(1e-12);
        await Assert.That(curve.StepDomain.Min).IsEqualTo(values[at + 3]).Within(5e-10);
        await Assert.That(curve.StepDomain.Max).IsEqualTo(values[at + 4]).Within(5e-10);
        var code = curve.Kind switch
        {
            LegacyConicKind.Circle => 14021,
            LegacyConicKind.Ellipse => 14022,
            LegacyConicKind.Parabola => 14023,
            _ => 14024,
        };
        await Assert.That(code).IsEqualTo((int)values[at + 5]);
        await Assert.That(curve.Dimension).IsEqualTo((int)values[at + 6]);
        await Assert.That(curve.IsSplineReversed).IsEqualTo(values[at + 7] != 0);
        var count = curve.PolarConversion is { } polar ? polar.Knots.Length : 0;
        await Assert.That(count).IsEqualTo((int)values[at + 8]);
    }

    private static async Task CheckSample(LegacyConicCurve curve, double spline, double step, double[] values, int offset)
    {
        var point = curve.Evaluate(spline);
        var jet = curve.EvaluateJet(spline);
        await Close(point.OffsetFrom(Vector(values, offset).AsPoint()));
        await Close(jet.FirstDerivative.Subtract(Vector(values, offset + 3)));
        await Close(jet.SecondDerivative.Subtract(Vector(values, offset + 6)));
        var analytic = curve.EvaluateStep(step);
        await Close(analytic.Position.OffsetFrom(Vector(values, offset + 9).AsPoint()));
        await Close(analytic.FirstDerivative.Subtract(Vector(values, offset + 12)));
        await Close(analytic.SecondDerivative.Subtract(Vector(values, offset + 15)));
        await Assert.That(curve.ToStepParameter(spline)).IsEqualTo(values[offset + 18]).Within(5e-10);
        await Assert.That(curve.TryToSplineParameter(step, out var mapped)).IsTrue();
        await Assert.That(mapped).IsEqualTo(values[offset + 19]).Within(5e-10);
    }

    private static Vector3d Vector(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Close(Vector3d difference) =>
        await Assert.That(difference.Length).IsEqualTo(0).Within(5e-10);
}
