using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.SurfaceTangentField3dTests;

internal sealed class TangentFieldArchiveTests
{
    /// <summary>Reads tangent fields written by SolidCore and sends managed output through its curve reader.</summary>
    [Test]
    [Arguments("ascii")]
    [Arguments("le")]
    [Arguments("be")]
    public async Task Should_round_trip_archived_tangent_fields(string key)
    {
        var native = await TangentFieldEvaluationTests.Reference();
        var row = native[key];
        var bytes = Array.ConvertAll(native[$"data-{key}"], value => checked((byte)value));
        var version = (ulong)row[1];
        var encoding = (LegacyDatabaseEncoding)row[0];
        var (curve, consumed) = LegacyCurveReader.Read(bytes, version, encoding);
        await Assert.That(consumed).IsEqualTo((int)row[2]);
        await Assert.That(consumed).IsEqualTo(bytes.Length);
        await Assert.That(row[3]).IsEqualTo(1);
        var field = (SurfaceTangentField3d)curve;
        await Assert.That(field.DirectionTypeCode).IsEqualTo(2UL);
        await TangentFieldEvaluationTests.CheckSamples(field, row, start: 4);

        var exported = LegacyCurveWriter.Write(field, version, encoding);
        var (restored, length) = LegacyCurveReader.Read(exported, version, encoding);
        await Assert.That(length).IsEqualTo(exported.Length);
        await Assert.That(field.ApproximatelyEquals((SurfaceTangentField3d)restored)).IsTrue();
        double[] samples = [0, .31, .68, 1];
        var replay = await LegacyNativeProbe.Evaluate("legacy-curve-probe", exported, version, (int)encoding, jets: false, samples);
        if (replay is { } values)
        {
            await Assert.That(values.Length).IsEqualTo(3 + samples.Length * 3);
            await Assert.That(values[0]).IsEqualTo(exported.Length);
            await Assert.That(values[1]).IsEqualTo(field.DomainStart);
            await Assert.That(values[2]).IsEqualTo(field.DomainEnd);
            for (var i = 0; i < samples.Length; i++)
                await Assert.That(field.Evaluate(samples[i]).Subtract(TangentFieldEvaluationTests.ReadVector(values, 3 + i * 3)).Length)
                    .IsLessThan(3e-13);
        }
    }

    /// <summary>Preserves archived unsigned direction codes outside the signed range in text and binary.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_preserve_an_unrecognized_unsigned_direction_code(LegacyDatabaseEncoding encoding)
    {
        var field = new SurfaceTangentField3d(TangentFieldEvaluationTests.Trace(curved: true),
            new(0, 1, .5), new(1, 0, -.5), ulong.MaxValue);
        var bytes = LegacyCurveWriter.Write(field, 36, encoding);
        var (restored, length) = LegacyCurveReader.Read(bytes, 36, encoding);
        await Assert.That(length).IsEqualTo(bytes.Length);
        await Assert.That(((SurfaceTangentField3d)restored).DirectionTypeCode).IsEqualTo(ulong.MaxValue);
        await Assert.That(field.ApproximatelyEquals((SurfaceTangentField3d)restored)).IsTrue();
    }
}
