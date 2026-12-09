// Adapts the 120-degree planar prism in solidcore-ops/tests/blend.rs, issue #3351.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedPlanarEndedRoundTests
{
    /// <summary>Reports the native chord floor and preserves exact planar-ended geometry at and above it.</summary>
    [Test]
    [Arguments(4.5e-5, false)]
    [Arguments(5e-9, false)]
    [Arguments(null, true)]
    [Arguments(4.7e-5, true)]
    public async Task Should_round_the_native_120_degree_prism_at_its_certified_floor(double? prescribedRadius, bool admitted)
    {
        const double tolerance = 1e-5;
        const double height = 10;
        var halfTurn = Math.PI / 3;
        var inset = 10 / Math.Tan(halfTurn);
        var profile = new PlanarProfileLoop([
            new ProfileLine(new(0, 0), new(20, 0)),
            new ProfileLine(new(20, 0), new(20, 10)),
            new ProfileLine(new(20, 10), new(inset, 10)),
            new ProfileLine(new(inset, 10), new(0, 0)),
        ]);
        var primitive = BrepPrimitives.CreateProfilePrism(new PlanarProfileRegion(profile), Frame3d.Identity, 0, height);
        var input = BrepConverter.ToRecordWithRadialUses(primitive) with { Tolerance = tolerance };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = JsonSerializer.Serialize(input);
        var sourceVolume = stock.GetVolume(1e-11);
        var edge = new BrepEdgeId(Enumerable.Range(0, stock.Edges.Length).Single(index =>
        {
            var guide = stock.GetEdge(new(index));
            return guide.Curve.Evaluate(guide.Interval.Midpoint) == new Point3d(0, 0, 5);
        }));
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(sourceVolume).IsEqualTo((200 - 5 * inset) * height).Within(1e-10);
        await Assert.That(stock.GetRadialEdgeUses(edge).Length).IsEqualTo(2);
        await Assert.That(input.Edges[edge.Index].Curve is SegmentRecord).IsTrue();
        await Assert.That(stock.TryBoundEdgeTrimGap(edge, tolerance, out var heldGap)).IsTrue();
        await Assert.That(heldGap).IsLessThan(1e-10);

        var floor = 8 * tolerance / (2 * Math.Sin(halfTurn)) * (1 + 1e-6);
        var radius = prescribedRadius ?? floor;
        if (prescribedRadius is null)
        {
            var below = BrepOperations.TryRoundSelectedEdges(input, [new(edge, 4.5e-5)], out _, out _, out var measured);
            await Assert.That(below).IsFalse();
            var boundary = measured ?? throw new InvalidOperationException("The input did not report its certified minimum radius.");
            await Assert.That(boundary.SmallestRadius).IsEqualTo(floor).Within(1e-14);
            radius = boundary.SmallestRadius;
        }
        var success = BrepOperations.TryRoundSelectedEdges(input, [new(edge, radius)], out var output, out var made, out var refusal);

        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        await Assert.That(success).IsEqualTo(admitted);
        if (!admitted)
        {
            await Assert.That(output).IsNull();
            await Assert.That(made.IsEmpty).IsTrue();
            var reason = refusal ?? throw new InvalidOperationException("The proved prism refusal has no resolution details.");
            await Assert.That(reason.Edge).IsEqualTo(edge);
            await Assert.That(reason.TurnRadians).IsEqualTo(2 * halfTurn).Within(1e-12);
            await Assert.That(reason.Tolerance).IsEqualTo(tolerance);
            await Assert.That(reason.SmallestRadius).IsEqualTo(floor).Within(1e-14);
            return;
        }

        await Assert.That(refusal).IsNull();
        var record = output ?? throw new InvalidOperationException("The accepted prism has no result.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((7, 15, 10));
        var face = made.Single();
        await Assert.That(face.Index).IsEqualTo(input.Faces.Length);
        await Assert.That((record.Faces[face.Index].SurfaceLabel as CylinderSurfaceRecord)?.Radius).IsEqualTo((double?)radius);
        var removed = height * radius * radius * (Math.Tan(halfTurn) - halfTurn);
        await Assert.That(sourceVolume - solid.GetVolume(1e-11)).IsEqualTo(removed).Within(1e-10);

        var selectedGuide = stock.GetEdge(edge);
        var shortened = Enumerable.Range(0, stock.Edges.Length).Select(index => new BrepEdgeId(index))
            .Where(id => id != edge && (TouchesGuide(stock.GetEdge(id).StartVertex) || TouchesGuide(stock.GetEdge(id).EndVertex)))
            .ToArray();
        await Assert.That(shortened.Length).IsEqualTo(4);
        foreach (var id in shortened)
        {
            await Assert.That(stock.GetEdge(id).Curve is BSplineCurve).IsTrue();
            var replacement = solid.GetEdge(id);
            await Assert.That(replacement.Curve is BSplineCurve { Degree: 1, Weights.IsEmpty: true } spline &&
                spline.Knots is [0, 0, 1, 1]).IsTrue();
            await Assert.That((replacement.Interval.Min, replacement.Interval.Max)).IsEqualTo((0d, 1d));

            var uses = solid.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var oldUse in stock.GetRadialEdgeUses(id).ToArray())
            {
                var newUse = uses.Single(use => use.Face == oldUse.Face);
                var original = ReadTrim(stock, oldUse);
                var rewritten = ReadTrim(solid, newUse);
                await Assert.That(rewritten.ParameterCurve.GetType()).IsEqualTo(original.ParameterCurve.GetType());
                await Assert.That((rewritten.ParameterCurve.DomainStart, rewritten.ParameterCurve.DomainEnd)).IsEqualTo((0d, 1d));
                await Assert.That(rewritten.IsReversed).IsEqualTo(original.IsReversed);
            }
            await Assert.That(solid.TryBoundEdgeTrimGap(id, tolerance, out var pairedLift)).IsTrue();
            await Assert.That(pairedLift).IsLessThanOrEqualTo(tolerance);
        }

        bool TouchesGuide(BrepVertexId? vertex) => vertex == selectedGuide.StartVertex || vertex == selectedGuide.EndVertex;
    }

    private static BrepTrim ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoopTrim(new BrepFaceUse(use.Face, false), body.GetFace(use.Face).Loops[use.LoopIndex], use.TrimIndex);
}
