using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tests.RationalConic2dTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class ReadRationalConicTests
{
    /// <summary>Checks that the archived rational form consumes the native record and evaluates in its stored chart.</summary>
    [Test]
    [Arguments("conic-ascii")]
    [Arguments("conic-le")]
    [Arguments("conic-be")]
    public async Task Should_load_native_rational_conic_records_and_keep_their_chart(string key)
    {
        var native = await EvaluateTests.ReadReference();
        var bytes = native[$"data-{key}"].Select(value => (byte)value).ToArray();
        var row = native[key];
        var (curve, consumed) = LegacyCurveReader.Read(bytes, 36, (LegacyDatabaseEncoding)row[0]);
        await Assert.That(curve).IsTypeOf<RationalConic2d>();
        await Assert.That(consumed).IsEqualTo((int)row[1]);
        await Assert.That(consumed).IsEqualTo(bytes.Length);
        await Assert.That(curve.DomainStart).IsEqualTo(row[2]);
        await Assert.That(curve.DomainEnd).IsEqualTo(row[3]);
        for (var i = 4; i < row.Length; i += 10)
        {
            var jet = curve.EvaluateJet(row[i], SplineKnotSide.Right);
            await Assert.That(jet.Position.OffsetFrom(new(row[i + 1], row[i + 2], row[i + 3])).Length).IsLessThan(1e-12);
            await Assert.That(jet.FirstDerivative.Subtract(new(row[i + 4], row[i + 5], row[i + 6])).Length).IsLessThan(1e-12);
            await Assert.That(jet.SecondDerivative.Subtract(new(row[i + 7], row[i + 8], row[i + 9])).Length).IsLessThan(1e-11);
        }
    }
}
