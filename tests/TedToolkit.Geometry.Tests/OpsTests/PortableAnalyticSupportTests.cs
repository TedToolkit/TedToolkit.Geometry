using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PortableAnalyticSupportTests
{
    [Test]
    public async Task Should_keep_an_authored_analytic_record_and_classify_a_serialized_spline_fit()
    {
        var authored = new PlaneSurfaceRecord(new(100, 200, 4), new(2, 0, 0), new(0, 3, 0));
        await Assert.That(SurfaceOperations.TryRecognizeAnalyticSupport(authored, 0, out var original)).IsTrue();
        await Assert.That(ReferenceEquals(original!.Support, authored)).IsTrue();
        await Assert.That(original.IsCertified).IsTrue();

        var warped = new BSplineSurface(1, 1, [new(100, 200, 4), new(100, 203, 4), new(102, 200, 4), new(102, 203, 4.0001)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var portable = JsonSerializer.Deserialize<SurfaceRecord>(JsonSerializer.Serialize(SurfaceConverter.ToRecord(warped)))!;
        await Assert.That(SurfaceOperations.TryRecognizeAnalyticSupport(portable, 0, out _)).IsFalse();
        await Assert.That(SurfaceOperations.TryRecognizeAnalyticSupport(portable, .001, out var sampled)).IsTrue();
        await Assert.That(sampled!.Support is PlanarSurfaceRecord).IsTrue();
        await Assert.That(sampled.IsCertified).IsFalse();
        await Assert.That(sampled.MaximumSampleDeviation!.Value).IsGreaterThan(0);
        await Assert.That(sampled.MaximumSampleDeviation!.Value).IsLessThan(.001);
        await Assert.That(() => SurfaceOperations.TryRecognizeAnalyticSupport(portable, .001, out _, new(canceled: true)))
            .Throws<OperationCanceledException>();
    }
}
