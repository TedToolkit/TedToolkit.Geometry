using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyCurveReaderTests
{
    /// <summary>Replays exact native database bytes and compares the resulting domains, positions and differentiable quantities.</summary>
    [Test]
    [Arguments("parallel-v32-ascii")]
    [Arguments("perspective-v34-le")]
    [Arguments("perspective-v36-ascii")]
    [Arguments("rotation-v36-be")]
    [Arguments("nested-unknown")]
    [Arguments("spline-poly-v32-ascii")]
    [Arguments("spline-rational-v36-le")]
    [Arguments("spline-signed-v36-be")]
    [Arguments("spline-3d-as-2d")]
    [Arguments("hermite-stored-basis")]
    [Arguments("projected-offset-be")]
    [Arguments("composite-ascii")]
    [Arguments("nested-limit")]
    public async Task Should_match_native_curve_reads(string name)
    {
        var reference = await ReadReference();
        var expected = reference[name];
        await Assert.That(expected[2]).IsEqualTo(1);
        var bytes = ReadBytes(reference, name);
        var (curve, consumed) = LegacyCurveReader.Read(bytes, (ulong)expected[1], (LegacyDatabaseEncoding)expected[0]);
        await Assert.That(consumed).IsEqualTo((int)expected[3]);
        await Assert.That(consumed).IsEqualTo(bytes.Length);
        await Assert.That(curve.DomainStart).IsEqualTo(expected[4]);
        await Assert.That(curve.DomainEnd).IsEqualTo(expected[5]);
        var derivatives = expected[6] != 0;
        var size = derivatives ? 10 : 4;
        for (var i = 7; i + size <= expected.Length; i += size)
        {
            var parameter = expected[i];
            var point = curve.Evaluate(parameter);
            await Close(point.OffsetFrom(default), expected, i + 1);
            if (curve is ProjectedCurve3d projected)
            {
                await Assert.That(projected.Projection.TryProjectPoint(projected.SourceCurve.Evaluate(parameter), out var replay)).IsTrue();
                await Close(replay.OffsetFrom(default), expected, i + 1);
            }
            var jet = curve.EvaluateJet(parameter, SplineKnotSide.Right);
            await Close(jet.Position.OffsetFrom(default), expected, i + 1);
            if (derivatives)
            {
                await Close(jet.FirstDerivative, expected, i + 4);
                await Close(jet.SecondDerivative, expected, i + 7);
            }
        }
    }

    /// <summary>Checks that a stored nonorthonormal rotation map and its source survive immutable placement.</summary>
    [Test]
    public async Task Should_preserve_stored_projection_axes_through_placement()
    {
        var reference = await ReadReference();
        var (curve, _) = LegacyCurveReader.Read(ReadBytes(reference, "rotation-v36-be"), 36, LegacyDatabaseEncoding.BinaryBigEndian);
        var projection = (ProjectedCurve3d)curve;
        await Assert.That(projection.Projection.Axis).IsEqualTo(new Vector3d(0, 0, 2));
        await Assert.That(projection.Projection.Auxiliary).IsEqualTo(new Vector3d(1, .5, 1));
        if (!Frame3d.TryCreate(new(2, -1, 1), new(0, 1, 0), new(-1, 0, 0), out var frame))
            throw new InvalidOperationException("Cannot create the placement fixture.");
        var moved = projection.Transform(frame);
        var sample = reference["placed-rotation"];
        await Close(moved.Evaluate(sample[0]).OffsetFrom(default), sample, 1);
        await Assert.That(moved.Projection.Axis.Length).IsEqualTo(2).Within(1e-12);
    }

    /// <summary>Checks the managed representations used for offset, composite and signed spline records.</summary>
    [Test]
    public async Task Should_preserve_traversal_gaps_and_authored_homogeneous_controls()
    {
        var reference = await ReadReference();
        var composite = (CompositeCurve3d)LegacyCurveReader.Read(ReadBytes(reference, "composite-ascii"), 36, LegacyDatabaseEncoding.Ascii).Curve;
        await Assert.That(composite.IsClosed).IsTrue();
        var first = composite.Segments[0];
        var second = composite.Segments[1];
        await Assert.That(first.Reversed).IsFalse();
        await Assert.That(second.Reversed).IsTrue();
        await Assert.That(first.GapToNext).IsEqualTo(.25);
        await Assert.That(second.GapToNext).IsEqualTo(.5);
        var offsetProjection = (ProjectedCurve3d)LegacyCurveReader.Read(ReadBytes(reference, "projected-offset-be"), 36,
            LegacyDatabaseEncoding.BinaryBigEndian).Curve;
        var offset = (OffsetCurve3d)offsetProjection.SourceCurve;
        await Assert.That(offset.IsReversed).IsTrue();
        await Assert.That(offset.Distance).IsEqualTo(.125);
        var signed = (HomogeneousBSplineCurve)LegacyCurveReader.Read(ReadBytes(reference, "spline-signed-v36-be"), 36,
            LegacyDatabaseEncoding.BinaryBigEndian).Curve;
        await Assert.That(signed.ControlPoints[0].Weight).IsEqualTo(-1);
        await Assert.That(signed.ControlPoints[1].Weight).IsEqualTo(0);
        var jet = signed.EvaluateJet(3.5);
        await Assert.That(jet.FirstDerivative.X).IsEqualTo(2d / 3).Within(1e-12);
        await Assert.That(jet.SecondDerivative.X).IsEqualTo(-8d / 9).Within(1e-12);
    }

    /// <summary>Tests that the count advances through both a labelled ASCII record and a following binary record.</summary>
    [Test]
    public async Task Should_consume_exactly_one_record()
    {
        var reference = await ReadReference();
        var text = ReadBytes(reference, "spline-poly-v32-ascii");
        var binary = ReadBytes(reference, "spline-rational-v36-le");
        byte[] records = [.. text, .. binary];
        var first = LegacyCurveReader.Read(records, 32, LegacyDatabaseEncoding.Ascii);
        await Assert.That(first.BytesRead).IsEqualTo(text.Length);
        var second = LegacyCurveReader.Read(records.AsSpan(first.BytesRead), 36, LegacyDatabaseEncoding.BinaryLittleEndian);
        await Assert.That(second.BytesRead).IsEqualTo(binary.Length);
        var portable = CurveConverter.ToRecord(second.Curve);
        var roundTripped = CurveConverter.ToKernel(portable);
        await Assert.That(second.Curve.Evaluate(3.5).OffsetFrom(roundTripped.Evaluate(3.5)).Length).IsEqualTo(0);
    }

    /// <summary>Checks the native input limits and managed exception contract for malformed records.</summary>
    [Test]
    [Arguments("nested-excessive")]
    [Arguments("truncated")]
    [Arguments("oversized")]
    [Arguments("unsupported")]
    public async Task Should_refuse_invalid_or_unsupported_legacy_records(string name)
    {
        var reference = await ReadReference();
        var expected = reference[name];
        await Assert.That(expected[2]).IsEqualTo(0);
        var bytes = ReadBytes(reference, name);
        var encoding = (LegacyDatabaseEncoding)expected[0];
        var version = (ulong)expected[1];
        if (name == "unsupported")
            await Assert.That(() => LegacyCurveReader.Read(bytes, version, encoding)).Throws<NotSupportedException>();
        else
            await Assert.That(() => LegacyCurveReader.Read(bytes, version, encoding)).Throws<InvalidDataException>();
    }

    private static byte[] ReadBytes(IReadOnlyDictionary<string, double[]> reference, string name) =>
        Array.ConvertAll(reference[$"data-{name}"], value => checked((byte)value));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("legacy_curve", "TEDTOOLKIT_LEGACY_CURVE_REFERENCE");

    private static async Task Close(Vector3d value, double[] expected, int offset)
    {
        await Assert.That(value.X).IsEqualTo(expected[offset]).Within(7e-12);
        await Assert.That(value.Y).IsEqualTo(expected[offset + 1]).Within(7e-12);
        await Assert.That(value.Z).IsEqualTo(expected[offset + 2]).Within(7e-12);
    }
}
