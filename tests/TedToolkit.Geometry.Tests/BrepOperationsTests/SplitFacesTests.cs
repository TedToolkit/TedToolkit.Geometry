using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplitFacesTests
{
    /// <summary>Verifies sequential face splits, closed circular sections, and unchanged geometry when a tool misses.</summary>
    [Test]
    [Arguments("plane")]
    [Arguments("two-planes")]
    [Arguments("cylinder")]
    [Arguments("miss")]
    [Arguments("single")]
    public async Task Should_match_the_pinned_face_partitions(string scenario)
    {
        var body = scenario == "single" ? BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 10, 10) :
            BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var input = BrepConverter.ToRecordWithRadialUses(body);
        var ids = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        (SurfaceRecord Surface, Bounds2d Domain)[] tools = scenario switch
        {
            "two-planes" => [PlaneAt(3), PlaneAt(7)],
            "cylinder" => [(SurfaceConverter.ToRecord(new CylinderSurface3d(Frame3d.Identity.Translate(new(5, 5, 0)), 3)),
                new(0, -1, Math.Tau, 11))],
            "miss" => [PlaneAt(20)],
            "single" => [PlaneAt(3)],
            _ => [PlaneAt(5)],
        };
        var expected = (await CurvatureSampleReference.Read())[$"split-faces-{scenario}"];
        var outcome = BrepOperations.SplitFaces(input, ids, tools);
        await Assert.That(outcome.HasValue).IsEqualTo(expected[0] > 0);
        if (outcome is not { } changed)
            return;
        var result = BrepConverter.ToKernel(changed.Body, validateTopology: true);
        double[] values = [1, result.Faces.Length, result.Edges.Length, result.Vertices.Length,
            .. changed.AdditionalFaces.Order().Select(count => (double)count)];
        await SurfaceControlNetEditTests.CheckValues(values, expected, 0);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(body.GetSurfaceArea()).Within(1e-7);
        if (body.IsManifoldSolid)
        {
            await Assert.That(result.IsManifoldSolid).IsTrue();
            await Assert.That(result.GetVolume()).IsEqualTo(1000d).Within(1e-7);
        }
        var report = result.CheckBrep(BrepValidationLevel.Full);
        if (!report.IsValid)
            throw new InvalidOperationException($"Invalid {scenario} face split. {string.Join(", ", report.Findings)}.");
        await Assert.That(BrepConverter.ToKernel(input).Faces.Length).IsEqualTo(ids.Length);
    }

    /// <summary>Verifies refusal of a duplicate face selection and observes cancellation before editing.</summary>
    [Test]
    public async Task Should_reject_duplicate_face_ids_and_observe_cancellation()
    {
        var input = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        await Assert.That(() => BrepOperations.SplitFaces(input, [new(0), new(0)], [PlaneAt(5)])).Throws<ArgumentException>();
        using var canceled = new CancellationTokenSource();
        canceled.Cancel();
        await Assert.That(() => BrepOperations.SplitFaces(input, [new(0)], [PlaneAt(5)], canceled.Token)).Throws<OperationCanceledException>();
    }

    private static (SurfaceRecord Surface, Bounds2d Domain) PlaneAt(double x) =>
        (SurfaceConverter.ToRecord(new PlanarSurface3d(new(x, 0, 0), new(0, 1, 0), new(0, 0, 1))), new(-1, -1, 11, 11));
}
