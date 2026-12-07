// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Uses the fixture from solidcore/tests/boolean_api.rs::a_slab_a_hair_past_a_fillets_tangent_line_joins_valid.

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundedSlabUnionProvenanceTests
{
    private const double Tolerance = 1e-5;
    private const double Numerical = 1e-9;

    /// <summary>Transfers the tangent edge's value in both operand orders and dispatches split rules for near contacts.</summary>
    [Test]
    [Arguments(1e-5, false)]
    [Arguments(1e-5, true)]
    [Arguments(2e-5, false)]
    [Arguments(2e-5, true)]
    [Arguments(2.5e-5, false)]
    [Arguments(2.5e-5, true)]
    [Arguments(1e-4, false)]
    [Arguments(1e-4, true)]
    public async Task Should_keep_the_authored_round_rail_value_in_both_operand_orders(double offset, bool swapped)
    {
        var (rounded, slab) = CreateOperands(offset);
        var roundFace = FindRound(rounded);
        var rail = rounded.GetFaceEdgeIds(roundFace).Single(id =>
        {
            var edge = rounded.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            return Math.Abs(a.X - 2) < Numerical && Math.Abs(b.X - 2) < Numerical &&
                Math.Abs(a.Y) < Numerical && Math.Abs(b.Y) < Numerical && Math.Abs(a.Z - b.Z) > Numerical;
        });
        var calls = new RuleCalls();
        var tagged = new BrepProvenance(rounded).WithEdge(rail, new RailValue(rail, 0, calls));
        var tool = new BrepProvenance(slab);
        var result = swapped ? Join(tool, tagged) : Join(tagged, tool);

        var away = offset >= 1e-4;
        await Assert.That(result.Body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((result.Body.Faces.Length, result.Body.Edges.Length, result.Body.Vertices.Length))
            .IsEqualTo(away ? (11, 27, 18) : (11, 26, 17));
        await Assert.That(result.Body.GetVolume()).IsEqualTo(1110 + 10 * Math.PI).Within(1e-8);

        var carries = Enumerable.Range(0, result.Body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => result.GetEdge<RailValue>(id) is not null).Select(ReadTaggedSpan).OrderBy(span => span.Low).ToArray();
        await Assert.That(carries.Length).IsEqualTo(away ? 1 : 2);
        var resultRound = FindRound(result.Body);
        for (var i = 0; i < carries.Length; i++)
        {
            var (id, low, high, value) = carries[i];
            await Assert.That(result.Body.GetRadialEdgeUses(id).ToArray().Any(use => use.Face == resultRound)).IsTrue();
            await Assert.That(low).IsEqualTo(5d * i).Within(Numerical);
            await Assert.That(high).IsEqualTo(away ? 10d : 5d * (i + 1)).Within(Numerical);
            await Assert.That(value.Source).IsEqualTo(rail);
            await Assert.That(value.SplitStage).IsEqualTo(2 * i);
        }
        await Assert.That(calls.Splits).IsEqualTo(away ? 0 : 2);
        await Assert.That(tagged.GetEdge<RailValue>(rail)!.SplitStage).IsEqualTo(0);

        (BrepEdgeId Id, double Low, double High, RailValue Value) ReadTaggedSpan(BrepEdgeId id)
        {
            var edge = result.Body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min).Z;
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).Z;
            return (id, Math.Min(a, b), Math.Max(a, b), result.GetEdge<RailValue>(id)!);
        }
    }

    /// <summary>Preserves the refusal for a value on the merged planar floor.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_attributed_floor_merge_refusal(bool swapped)
    {
        var (rounded, slab) = CreateOperands(2.5e-5);
        var floor = Enumerable.Range(0, rounded.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            rounded.GetFace(id).Surface.ControlPoints.ToArray().All(point => point.Z == 0));
        var tagged = new BrepProvenance(rounded).WithFace(floor, new RailValue(default, 0, new RuleCalls()));
        var tool = new BrepProvenance(slab);

        var error = await Assert.That(() => swapped ? Join(tool, tagged) : Join(tagged, tool)).Throws<NotSupportedException>();
        await Assert.That(error?.Message).IsEqualTo("The native radial order of a merged attributed planar face is required.");
    }

    private static (Brep Rounded, Brep Slab) CreateOperands(double offset)
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var corner = Enumerable.Range(0, block.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = block.GetEdge(id);
            var a = block.GetVertex(edge.StartVertex!.Value).Point;
            var b = block.GetVertex(edge.EndVertex!.Value).Point;
            return a.X == 0 && b.X == 0 && a.Y == 0 && b.Y == 0;
        });
        if (!ExactRoundBuilder.TryRoundEdges(block, [corner], 2, out var rounded))
            throw new InvalidOperationException("The original block round could not be constructed.");
        return (rounded!, BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2 + offset, -5, 0)), 6, 10, 5));
    }

    private static BrepFaceId FindRound(Brep body) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
        .Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel);

    private static BrepProvenance Join(BrepProvenance first, BrepProvenance second) =>
        BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, Tolerance);

    private sealed class RuleCalls
    {
        internal int Splits;
    }

    private sealed record RailValue(BrepEdgeId Source, int SplitStage, RuleCalls Calls) : IBrepProvenance<RailValue>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 58;

        public RailValue Split(RailValue? child)
        {
            Interlocked.Increment(ref Calls.Splits);
            return this with { SplitStage = (child?.SplitStage ?? 0) + 1 };
        }

        public RailValue Merge(RailValue? survivor) => throw new InvalidOperationException("The rail value must not be merged.");

        public RailValue Coincident(RailValue? survivor) => throw new InvalidOperationException("The rail value must use the edge copy rule.");
    }
}
