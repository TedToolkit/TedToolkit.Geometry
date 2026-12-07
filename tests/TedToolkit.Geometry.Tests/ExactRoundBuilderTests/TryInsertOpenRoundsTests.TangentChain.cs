using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryInsertOpenRoundsTests
{
    /// <summary>Verifies native tangent chains, including remapping distinct and coalesced selections to the right faces.</summary>
    [Test]
    [Arguments("chain-two", false)]
    [Arguments("chain-three-reversed", true)]
    [Arguments("chain-and-apart", false)]
    [Arguments("chain-and-apart", true)]
    public async Task Should_return_the_same_face_for_each_member_of_a_continuous_chain(string key, bool reverse)
    {
        double[] joints = key == "chain-three-reversed" ? [.6, 2.1] : [1.2];
        var includeOther = key == "chain-and-apart";
        var (source, chain) = CreateSplitRoundGuide(joints, rolled: false);
        var selected = chain.ToList();
        var other = includeOther ? FindEdge(source, new(1.5, 2, 0)) : (BrepEdgeId?)null;
        if (other is { } separate)
            selected.Insert(reverse ? selected.Count : 1, separate);
        if (reverse)
            selected.Reverse();
        var native = await ReadReference(key);
        BrepEdgeId[] picks = [.. selected];

        var built = ExactRoundBuilder.TryInsertOpenRounds(source, picks, Radius, out var result, out var faces);

        await Assert.That(built).IsEqualTo(native[0] == 1);
        var body = result!;
        var representative = faces[selected.FindIndex(edge => edge != other)];
        await Assert.That(faces.Count).IsEqualTo(picks.Length);
        for (var i = 0; i < selected.Count; i++)
        {
            if (selected[i] != other)
                await Assert.That(faces[i]).IsEqualTo(representative);
            else
                await Assert.That(faces[i]).IsNotEqualTo(representative);
        }
        var rail = FindEdge(body, new(1.5, Radius, 1));
        await Assert.That(body.GetRadialEdgeUses(rail).ToArray().Any(use => use.Face == representative)).IsTrue();
        if (other is { } distinct)
        {
            var secondRail = FindEdge(body, new(1.5, 2 - Radius, 0));
            await Assert.That(body.GetRadialEdgeUses(secondRail).ToArray().Any(use => use.Face == faces[selected.IndexOf(distinct)])).IsTrue();
        }
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[6] == 1);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[4]).Within(5 * Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[5]).Within(5 * Tolerance);
        for (var i = 0; i < joints.Length; i++)
        {
            var diagonal = Radius / Math.Sqrt(2);
            var point = new Point3d(joints[i], Radius - diagonal, 1 - Radius + diagonal);
            var divider = Enumerable.Range(0, body.Edges.Length).Any(j =>
            {
                var edge = body.GetEdge(new(j));
                return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(point).Length <= Tolerance;
            });
            await Assert.That(divider).IsEqualTo(native[7 + i] == 1);
        }
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(6d).Within(Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    /// <summary>Verifies native refusal when the joined chain needs an unsupported tangent rollover at its junction.</summary>
    [Test]
    public async Task Should_keep_the_source_when_the_chain_needs_a_rollover()
    {
        var (source, edges) = CreateSplitRoundGuide([1.2], rolled: true);
        var picks = Array.ConvertAll(edges, id => source.GetEdge(id));
        var native = await ReadReference("chain-rolled-strip");

        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, edges, Radius, out var body, out var faces)).IsEqualTo(native[0] == 1);
        await Assert.That(body).IsNull();
        await Assert.That(faces.Count).IsEqualTo(0);
        for (var i = 0; i < edges.Length; i++)
            await Assert.That(source.GetEdge(edges[i])).IsEqualTo(picks[i]);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(6d).Within(Tolerance);
    }

    private static (Brep Body, BrepEdgeId[] Chain) CreateSplitRoundGuide(double[] joints, bool rolled)
    {
        var source = rolled ? SplitBox(2, bothStrips: false) : BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var guide = FindEdge(source, new(1.5, 0, 1));
        var edge = source.GetEdge(guide);
        var x0 = edge.Curve.Evaluate(edge.Interval.Min).X;
        var x1 = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).X;
        var vertices = new List<BrepVertex>(source.Vertices.ToArray());
        var splits = new List<(double Parameter, BrepVertexId Vertex)>();
        foreach (var x in joints)
        {
            var t = edge.Interval.Evaluate((x - x0) / (x1 - x0));
            splits.Add((t, new(vertices.Count)));
            vertices.Add(new(edge.Curve.Evaluate(t)) { Tolerance = edge.Tolerance });
        }
        splits.Sort(static (a, b) => a.Parameter.CompareTo(b.Parameter));
        var (divided, pieces) = source.ApplyBoundarySplits([.. vertices], new() { [guide] = splits }, default,
            preserveMatchedTrimParameters: true);
        return (divided, pieces[guide]);
    }
}
