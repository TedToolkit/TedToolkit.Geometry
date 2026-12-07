// Replays an_edge_on_a_traced_intersection_builds in SolidCore's solidcore-ops/src/network.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

/// <summary>Tests affine surface intersection traces used as sampled boundary edges.</summary>
public sealed class TracedBoundaryNetworkChainTests
{
    /// <summary>Verifies that a portable traced edge fits the intersection between two planar supports.</summary>
    [Test]
    public async Task Should_loft_through_a_portable_traced_plane_intersection()
    {
        var leader = new SplineCurveRecord(1, [new(0, .001, 0), new(10, 10.001, 0)], [0, 0, 1, 1], []);
        BoundaryNetworkCurveRecord[] sections =
        [
            new BoundaryNetworkCurveRecord.Points([new(0, 0, -5), new(10, 10, -5)]),
            new BoundaryNetworkCurveRecord.EdgeChain([new(CreateTrace(leader), new(0, 1))]),
            new BoundaryNetworkCurveRecord.Points([new(0, 0, 5), new(10, 10, 5)]),
        ];
        var saved = JsonSerializer.Deserialize<BoundaryNetworkCurveRecord[]>(JsonSerializer.Serialize(sections))!;

        const double fitTolerance = 1e-4;
        var fit = SurfaceOperations.CreateBoundaryNetworkSurface(saved, [], .01, fitTolerance);
        var surface = SurfaceConverter.ToKernel(fit.Surface);

        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(fitTolerance);
        await Assert.That(surface.Evaluate(.25, .5).OffsetFrom(new(2.5005, 2.5005, 0)).Length).IsLessThan(1e-6);
        for (var u = 0; u <= 8; u++)
        for (var v = 0; v <= 8; v++)
        {
            var point = surface.Evaluate(u / 8d, v / 8d);
            await Assert.That(point.X).IsEqualTo(point.Y).Within(1e-6);
        }
    }

    /// <summary>Verifies that only the active affine span is prepared and that chain traversal follows the reversed trim.</summary>
    [Test]
    public async Task Should_reverse_a_traced_edge_trim_within_one_affine_leader_span()
    {
        var leader = new SplineCurveRecord(1, [new(0, .001, 0), new(10, 10.001, 0), new(8, 15, 0)],
            [2, 2, 4, 6, 6], []);
        var source = new BoundaryNetworkCurveRecord.EdgeChain([new(CreateTrace(leader), new(2.5, 3.5), IsReversed: true)]);

        var trace = BoundaryNetworkCurveConverter.ToKernel(source);

        await Assert.That(trace.JointParameters.Length).IsEqualTo(0);
        await Assert.That(trace.Spline.Evaluate(0).OffsetFrom(new(7.5005, 7.5005, 0)).Length).IsLessThan(1e-6);
        await Assert.That(trace.Spline.Evaluate(1).OffsetFrom(new(2.5005, 2.5005, 0)).Length).IsLessThan(1e-6);
    }

    /// <summary>Verifies that exact sketch chains and sampled traces with a nonaffine leader remain unsupported.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_trace_without_an_affine_sampled_edge_representation(bool exactSketch)
    {
        SplineCurveRecord leader = exactSketch
            ? new(1, [new(0, .001, 0), new(10, 10.001, 0)], [0, 0, 1, 1], [])
            : new(2, [new(0, .001, 0), new(5, 3, 0), new(10, 10.001, 0)], [0, 0, 0, 1, 1, 1], []);
        var piece = new BoundaryNetworkPieceRecord(CreateTrace(leader), new(0, 1));
        BoundaryNetworkCurveRecord source = exactSketch ? new BoundaryNetworkCurveRecord.Chain([piece]) :
            new BoundaryNetworkCurveRecord.EdgeChain([piece]);

        await Assert.That(() => BoundaryNetworkCurveConverter.ToKernel(source)).Throws<NotSupportedException>();
    }

    private static SurfaceIntersectionCurveRecord CreateTrace(SplineCurveRecord leader)
    {
        var diagonal = Math.Sqrt(.5);
        return new(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)),
            new PlaneSurfaceRecord(default, new(diagonal, diagonal, 0), new(0, 0, 1)), leader, 1e-6);
    }
}
