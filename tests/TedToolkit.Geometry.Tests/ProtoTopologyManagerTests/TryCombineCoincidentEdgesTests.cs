namespace TedToolkit.Geometry.Tests;

internal sealed class TryCombineCoincidentEdgesTests
{
    /// <summary>Matches native transfer of reverse curves, tolerances, edge uses, overlaps, and face incidence.</summary>
    [Test]
    public async Task Should_transfer_the_reversed_definition_and_its_relationships()
    {
        var topology = new ProtoTopologyManager(.01);
        var a = topology.AddVertex(default, 1e-5);
        var b = topology.AddVertex(new(2, 0, 0), 1e-5);
        var c = topology.AddVertex(new(3, 0, 0), 1e-5);
        var first = topology.AddEdge(new(new LineSegment3d(default, new(2, 0, 0)), new(0, 1), a, b));
        var second = topology.AddEdge(new ProtoEdge(new Line3d(new(12, 0, 0), new(-1, 0, 0)), new(10, 12), b, a)
        {
            Tolerance = 2e-5,
        });
        var next = topology.AddEdge(new(new LineSegment3d(new(2, 0, 0), new(3, 0, 0)), new(0, 1), b, c));
        var sheetA = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        var sheetB = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 1);
        var face = topology.AddCoincidentFace((sheetA, new(0)), (sheetB, new(0)));
        topology.RelateCoincidentFace(first, face);
        topology.RelateCoincidentFace(second, face);
        topology.RelateOverlappingEdges(second, next);
        var group = (await CurvatureSampleReference.Read())["proto-edge-overlap-group"];
        var candidates = topology.GetOverlappingEdgeGroup(second);
        await Assert.That(candidates.Length).IsEqualTo((int)group[0]);
        await Assert.That(candidates.SequenceEqual([next, second])).IsEqualTo(group[1] == 1);

        await Assert.That(topology.TryCombineCoincidentEdges(first, second, 1e-5)).IsTrue();

        var native = (await CurvatureSampleReference.Read())["proto-edge-combine"];
        var result = topology.GetEdge(first);
        await Assert.That(result.OtherCurves.Length + 1).IsEqualTo((int)native[0]);
        await Assert.That(result.Tolerance).IsEqualTo(native[1]);
        var reversed = result.OtherCurves.Span[0];
        await Assert.That(reversed.IsReversed).IsTrue();
        await Assert.That(reversed.Interval).IsEqualTo(new ParameterInterval(10, 12));
        await Assert.That(reversed.Curve.Evaluate(reversed.Interval.Max).X).IsEqualTo(native[2]).Within(1e-12);
        await Assert.That(reversed.Curve.Evaluate(reversed.Interval.Min).X).IsEqualTo(native[3]).Within(1e-12);
        await Assert.That(topology.GetOverlappingEdges(first).SequenceEqual([next])).IsEqualTo(native[4] == 1);
        await Assert.That(topology.GetOverlappingEdges(next).SequenceEqual([first])).IsTrue();
        await Assert.That(topology.GetOverlappingEdgeGroup(first).SequenceEqual([next, first])).IsTrue();
        await Assert.That(topology.GetCoincidentEdges(face).Length).IsEqualTo((int)native[5]);
        await Assert.That(topology.GetCoincidentEdges(face).SequenceEqual([first])).IsTrue();
        await Assert.That(topology.GetIncidentEdges(a).Length).IsEqualTo((int)native[6]);
        await Assert.That(topology.GetIncidentEdges(b).Length).IsEqualTo((int)native[7]);
        Action readRemoved = () => topology.GetEdge(second);
        await Assert.That(readRemoved).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects a midpoint crossing or a partial run without modifying either edge.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_require_a_certificate_for_both_whole_curves(bool partialRun)
    {
        var topology = new ProtoTopologyManager(.01);
        var a = topology.AddVertex(default, 1e-5);
        var b = topology.AddVertex(new(2, 0, 0), 1e-5);
        var first = topology.AddEdge(new(new LineSegment3d(default, new(2, 0, 0)), new(0, 1), a, b));
        var curve = partialRun ? new LineSegment3d(new(.2, 0, 0), new(1.8, 0, 0))
            : new LineSegment3d(new(0, -.2, 0), new(2, .2, 0));
        var other = topology.AddEdge(new(curve, new(0, 1), a, b));

        await Assert.That(topology.TryCombineCoincidentEdges(first, other, 1e-5)).IsFalse();
        await Assert.That(topology.GetIncidentEdges(a).SequenceEqual([first, other])).IsTrue();
        await Assert.That(topology.GetEdge(first).OtherCurves.IsEmpty).IsTrue();
        await Assert.That(topology.GetEdge(other).Interval).IsEqualTo(new ParameterInterval(0, 1));
    }
}
