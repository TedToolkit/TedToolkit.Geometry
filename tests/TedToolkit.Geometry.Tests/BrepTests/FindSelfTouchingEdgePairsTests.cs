// Adapts the disjoint-face and crack checks in solidcore/src/boolean/api_brep.rs.

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class FindSelfTouchingEdgePairsTests
{
    [Test]
    public async Task Should_pair_distinct_sheets_at_their_shared_edge_vertices()
    {
        var body = MakeSheets();
        var pairs = body.FindSelfTouchingEdgePairs();
        await Assert.That(pairs.Length).IsEqualTo(2);
        await Assert.That(pairs[0]).IsEqualTo(new BrepTouchingEdgePair(new(0), new(4), false));
        await Assert.That(pairs[1]).IsEqualTo(new BrepTouchingEdgePair(new(0), new(8), true));
        await Assert.That(body.Edges.Length).IsEqualTo(17);
        await Assert.That(() => body.FindSelfTouchingEdgePairs(new(canceled: true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_reject_a_copy_that_shares_a_face_with_an_already_assigned_copy()
    {
        var body = MakeSheets(sharedFace: true);
        var pairs = body.FindSelfTouchingEdgePairs();
        await Assert.That(pairs.Length).IsEqualTo(1);
        await Assert.That(pairs[0]).IsEqualTo(new BrepTouchingEdgePair(new(0), new(4), false));
    }

    [Test]
    public async Task Should_exclude_a_crack_that_reuses_an_edge_on_one_face()
    {
        var body = MakeSheets(cracked: true);
        var pairs = body.FindSelfTouchingEdgePairs();
        await Assert.That(pairs.Length).IsEqualTo(1);
        await Assert.That(pairs[0]).IsEqualTo(new BrepTouchingEdgePair(new(4), new(8), false));
    }

    [Test]
    public async Task Should_join_reversed_copies_and_keep_their_radial_incidence()
    {
        var attribute = new BrepEdgeMassAttribute(2, .1);
        var source = MakeSheets(count: 2, withWire: false).WithEdgeMassAttribute(new(4), attribute);
        await Assert.That(source.TryGlueSelfTouchingEdges(out var body, out var joined)).IsTrue();
        await Assert.That(joined).IsEqualTo(1);
        await Assert.That(body.Edges.Length).IsEqualTo(source.Edges.Length - 1);
        await Assert.That(body.Vertices.ToArray()).IsEquivalentTo(source.Vertices.ToArray());
        await Assert.That(body.GetEdge(new(0)).MassAttribute).IsEqualTo(attribute);
        await Assert.That(body.GetRadialEdgeUses(new(0)).Length).IsEqualTo(2);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.FindSelfTouchingEdgePairs()).IsEmpty();
    }

    [Test]
    public async Task Should_return_the_original_when_a_later_copy_has_conflicting_attributes()
    {
        var source = MakeSheets(count: 3, withWire: false).WithEdgeMassAttribute(new(4), new(1, .1))
            .WithEdgeMassAttribute(new(8), new(2, .1));
        await Assert.That(source.FindSelfTouchingEdgePairs().Length).IsEqualTo(2);
        await Assert.That(source.TryGlueSelfTouchingEdges(out var body, out var joined)).IsFalse();
        await Assert.That(ReferenceEquals(body, source)).IsTrue();
        await Assert.That(joined).IsEqualTo(0);
    }

    private static Brep MakeSheets(bool sharedFace = false, bool cracked = false, int count = 4, bool withWire = true)
    {
        var start = new Point3d(0, 0, 0);
        var end = new Point3d(1, 0, 0);
        var vertices = new List<BrepVertex> { new(start), new(end) };
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var shells = new List<BrepShell>();
        var range = new ParameterInterval(0, 1);
        Vector3d[] sides = [new(0, 1, 0), new(0, 0, 1), new(0, -1, 0), new(0, 0, -1)];
        for (var i = 0; i < count; i++)
        {
            var left = start.Along(sides[i], 1);
            var right = end.Along(sides[i], 1);
            var leftId = new BrepVertexId(vertices.Count);
            var rightId = new BrepVertexId(vertices.Count + 1);
            vertices.Add(new(left));
            vertices.Add(new(right));
            var firstEdge = edges.Count;
            var reverse = i == 1;
            ICurve3d guide = i switch
            {
                1 => new Line3d(end, new(-1, 0, 0)),
                3 => new LineSegment3d(start, end).ToBSplineCurve(),
                _ => new LineSegment3d(start, end),
            };
            edges.Add(new(guide, range, new(reverse ? 1 : 0), new(reverse ? 0 : 1)));
            edges.Add(new(new LineSegment3d(end, right), range, new(1), rightId));
            edges.Add(new(new LineSegment3d(left, right), range, leftId, rightId));
            edges.Add(new(new LineSegment3d(start, left), range, new(0), leftId));
            Point3d uv00 = new(0, 0, 0), uv10 = new(1, 0, 0), uv01 = new(0, 1, 0), uv11 = new(1, 1, 0);
            BrepEdgeUse[] uses =
            [
                new(new(firstEdge), reverse, reverse ? new LineSegment3d(uv10, uv00) : new LineSegment3d(uv00, uv10)),
                new(new(firstEdge + 1), false, new LineSegment3d(uv10, uv11)),
                new(new(firstEdge + 2), true, new LineSegment3d(uv01, uv11)),
                new(new(firstEdge + 3), true, new LineSegment3d(uv00, uv01)),
            ];
            loops.Add(new(uses));
            BrepLoopId[] faceLoops = i == 0 && cracked ? [new(i), new(i)]
                : i == 2 && sharedFace ? [new(i), new(1)] : [new(i)];
            faces.Add(new(new BSplineSurface(1, 1, [start, left, end, right], [0, 0, 1, 1], [0, 0, 1, 1]), faceLoops));
            shells.Add(new(new(0), [new(new(i), false), new(new(i), true)]));
        }
        // A wire with the same endpoints has no incident shell and cannot be a copy.
        if (withWire)
            edges.Add(new(new LineSegment3d(start, end), range, new(0), new(1)));
        BrepShellId[] shellIds = Enumerable.Range(0, count).Select(i => new BrepShellId(i)).ToArray();
        return new([.. vertices], [.. edges], [.. loops], [.. faces], [.. shells], [new(true, shellIds)]);
    }
}
