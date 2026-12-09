// Adapts solidcore-ops/tests/blend.rs::a_round_narrower_than_eight_tolerances_is_refused_naming_one_that_builds.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedRoundResolutionTests
{
    /// <summary>Applies the native circular-round chord floor to an ordinary square-ended box selection.</summary>
    [Test]
    [Arguments(4e-5, false)]
    [Arguments(5.5e-5, false)]
    [Arguments(5.7e-5, true)]
    [Arguments(null, true)]
    public async Task Should_require_eight_body_tolerances_across_the_selected_round(double? prescribedRadius, bool admitted)
    {
        const double bodyTolerance = 1e-5;
        var primitive = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var input = BrepConverter.ToRecordWithRadialUses(primitive) with { Tolerance = bodyTolerance };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = JsonSerializer.Serialize(input);
        var edge = Pick(stock, new(15, 0, 0));
        var guide = stock.GetEdge(edge);
        await Assert.That(input.Edges[edge.Index].Curve is SegmentRecord).IsTrue();
        await Assert.That(stock.GetRadialEdgeUses(edge).Length).IsEqualTo(2);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.Tolerance).IsEqualTo(bodyTolerance);
        await Assert.That(Math.Max(guide.Tolerance, stock.Tolerance)).IsEqualTo(bodyTolerance);
        var chordFloor = 8 * stock.Tolerance / (2 * Math.Sin(Math.PI / 4)) * (1 + 1e-6);
        var radius = prescribedRadius ?? chordFloor;
        await Assert.That(radius >= chordFloor).IsEqualTo(admitted);

        var rounded = BrepOperations.TryRoundSelectedEdges(input, [new(edge, radius)], out var output, out var made, out var refusal);

        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        await Assert.That(rounded).IsEqualTo(admitted)
            .Because($"input edge {edge.Index}, radius {radius:R}, result faces {output?.Faces.Length}, round IDs [{string.Join(',', made)}]");
        if (!admitted)
        {
            await Assert.That(output).IsNull();
            await Assert.That(made.IsEmpty).IsTrue();
            await CheckRefusal(refusal, edge, bodyTolerance, chordFloor);
            var oldRounded = BrepOperations.TryRoundSelectedEdges(input, [new(edge, radius)], out var oldOutput, out var oldFaces);
            await Assert.That(oldRounded).IsFalse();
            await Assert.That(oldOutput).IsNull();
            await Assert.That(oldFaces.IsEmpty).IsTrue();
            return;
        }

        await Assert.That(refusal).IsNull();
        var result = output ?? throw new InvalidOperationException("The admitted selection has no result.");
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var madeFace = result.Faces[made.Single().Index];
        await Assert.That((madeFace.SurfaceLabel as CylinderSurfaceRecord)?.Radius).IsEqualTo((double?)radius);
        var solid = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((7, 15, 10));
        var removed = 30 * radius * radius * (1 - Math.PI / 4);
        await Assert.That(stock.GetVolume(1e-10) - solid.GetVolume(1e-10)).IsEqualTo(removed).Within(1e-9);
    }

    /// <summary>Reports the first too-small request, including the individual edge zone in the depth floor.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_first_refusal_in_the_selected_edge_order(bool reverse)
    {
        const double bodyTolerance = 1e-5;
        const double rearTolerance = 5e-5;
        var primitive = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var front = Pick(primitive, new(15, 0, 0));
        var rear = Pick(primitive, new(15, 20, 0));
        var stock = BrepConverter.ToRecordWithRadialUses(primitive);
        var input = stock with
        {
            Tolerance = bodyTolerance,
            Edges = stock.Edges.SetItem(rear.Index, stock.Edges[rear.Index] with { Tolerance = rearTolerance }),
        };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetEdge(rear).Tolerance).IsEqualTo(rearTolerance);
        var before = JsonSerializer.Serialize(input);

        BrepEdgeRound frontRound = new(front, 4e-5);
        BrepEdgeRound rearRound = new(rear, 8e-5);
        BrepEdgeRound[] rounds = reverse ? [rearRound, frontRound] : [frontRound, rearRound];
        var accepted = BrepOperations.TryRoundSelectedEdges(input, rounds, out var output, out var faces, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        var chordFloor = 8 * bodyTolerance / (2 * Math.Sin(Math.PI / 4)) * (1 + 1e-6);
        var depthFloor = rearTolerance / (1 / Math.Cos(Math.PI / 4) - 1);
        await Assert.That(rearRound.Radius > chordFloor && rearRound.Radius < depthFloor).IsTrue();
        await CheckRefusal(refusal, rounds[0].Edge, reverse ? rearTolerance : bodyTolerance, reverse ? depthFloor : chordFloor);

        var unrelated = BrepOperations.TryRoundSelectedEdges(input, [frontRound, frontRound], out _, out _, out var otherRefusal);
        await Assert.That(unrelated).IsFalse();
        await Assert.That(otherRefusal).IsNull();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(input, rounds, out _, out _, out _, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => new(Enumerable.Range(0, body.Edges.Length).Single(index =>
    {
        var candidate = body.GetEdge(new(index));
        return candidate.Curve.Evaluate(candidate.Interval.Midpoint) == point;
    }));

    private static async Task CheckRefusal(BrepRoundTooSmallRefusal? refusal, BrepEdgeId edge, double tolerance, double smallest)
    {
        var details = refusal ?? throw new InvalidOperationException("The refused selection has no resolution details.");
        await Assert.That(details.Edge).IsEqualTo(edge);
        await Assert.That(details.TurnRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(details.Tolerance).IsEqualTo(tolerance);
        await Assert.That(details.SmallestRadius).IsEqualTo(smallest).Within(1e-14);
    }
}