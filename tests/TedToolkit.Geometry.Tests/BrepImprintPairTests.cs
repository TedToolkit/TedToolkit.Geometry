using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepImprintPairTests
{
    [Test]
    [Arguments("corner", false)]
    [Arguments("corner", true)]
    [Arguments("double-loop", false)]
    [Arguments("disjoint", false)]
    public async Task Should_report_native_imprints_and_pair_their_actual_section_topology(string name, bool swap)
    {
        var (a, b) = IntersectBodyFacesTests.Operands(name);
        var (first, second) = swap ? (b, a) : (a, b);
        var pair = first.ImprintBoth(second, 1e-5);
        var native = await CurvatureSampleReference.Read();
        var shape = native[$"body-face-imprint-{name}"];
        await SurfaceControlNetEditTests.CheckValues([pair.First.Faces.Length, pair.First.Edges.Length, pair.First.Vertices.Length,
            pair.Second.Faces.Length, pair.Second.Edges.Length, pair.Second.Vertices.Length],
            swap ? [.. shape[3..], .. shape[..3]] : shape, 0);
        var sections = native[$"body-face-sections-{name}"];
        var vertices = pair.Vertices.ToDictionary(v => v.First, v => v.Second);
        var segments = new List<((double X, double Y, double Z) A, (double X, double Y, double Z) B)>();
        foreach (var (left, right) in pair.Edges)
        {
            var e = pair.First.GetEdge(left);
            var f = pair.Second.GetEdge(right);
            var start = vertices[e.StartVertex!.Value];
            var end = vertices[e.EndVertex!.Value];
            await Assert.That((start == f.StartVertex && end == f.EndVertex) || (start == f.EndVertex && end == f.StartVertex)).IsTrue();
            var p = Coordinates(pair.Second.GetVertex(start).Point);
            var q = Coordinates(pair.Second.GetVertex(end).Point);
            segments.Add(p.CompareTo(q) <= 0 ? (p, q) : (q, p));
        }
        double[] observed = [pair.Edges.Length, vertices.Count, .. segments.Order().SelectMany(s =>
            new[] { s.A.X, s.A.Y, s.A.Z, s.B.X, s.B.Y, s.B.Z })];
        await SurfaceControlNetEditTests.CheckValues(observed, sections, 1e-8);
        foreach (var (left, right) in vertices)
            await Assert.That(pair.First.GetVertex(left).Point.OffsetFrom(pair.Second.GetVertex(right).Point).Length).IsLessThan(1e-8);
        await Assert.That(pair.Edges.Select(p => p.First.Index).SequenceEqual(pair.Edges.Select(p => p.First.Index).Order())).IsTrue();
        await Assert.That(pair.Vertices.Select(p => p.First.Index).SequenceEqual(pair.Vertices.Select(p => p.First.Index).Order())).IsTrue();
        await Assert.That(pair.Edges.Select(p => p.Second).Distinct().Count()).IsEqualTo(pair.Edges.Length);
        await Assert.That(vertices.Values.Distinct().Count()).IsEqualTo(vertices.Count);
        await Assert.That(pair.First.GetVolume()).IsEqualTo(first.GetVolume()).Within(1e-8);
        await Assert.That(pair.Second.GetVolume()).IsEqualTo(second.GetVolume()).Within(1e-8);
        await Assert.That(first.Edges.Length).IsEqualTo(12);
        await Assert.That(second.Edges.Length).IsEqualTo(12);

        static (double, double, double) Coordinates(Point3d p) => (Math.Round(p.X, 9), Math.Round(p.Y, 9), Math.Round(p.Z, 9));
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_place_the_existing_and_requested_mates_in_their_own_operand(bool onSecond, bool edge)
    {
        var (first, second) = IntersectBodyFacesTests.Operands("disjoint");
        var left = Imprint(first, false, 0, onSecond ? 1 : 0);
        var right = Imprint(second, true, 0, onSecond ? 0 : 1);
        var failure = await Assert.That(() => BrepImprintPair.FromSections(left, right, default)).Throws<BrepImprintConflictException>();
        var body = onSecond ? second : first;
        var other = onSecond ? first : second;
        await Assert.That(failure!.IsSecond).IsEqualTo(onSecond);
        await Assert.That(failure.Entity).IsEqualTo(Place(body, 0));
        await Assert.That(failure.Mate).IsEqualTo(Place(other, 0));
        await Assert.That(failure.Requested).IsEqualTo(Place(other, 1));

        BrepImprintEntity Place(Brep b, int index)
        {
            if (!edge)
                return new(b.GetVertex(new(index)).Point, null);
            var e = b.GetEdge(new(index));
            return new(b.GetVertex(e.StartVertex!.Value).Point, b.GetVertex(e.EndVertex!.Value).Point);
        }

        ProtoFaceSectionImprint Imprint(Brep b, bool side, int existing, int requested)
        {
            var edges = new Dictionary<(ProtoEdgeId, bool), BrepEdgeId>();
            var vertices = new Dictionary<ProtoVertexContactId, BrepVertexId>();
            if (edge)
            {
                edges.Add((new(2), side), new(existing));
                edges.Add((new(3), side), new(requested));
            }
            else
            {
                vertices.Add(new(new(2), 0, side), new(existing));
                vertices.Add(new(new(3), 0, side), new(requested));
            }
            return new(b, edges, vertices, new Dictionary<BrepFaceId, ImmutableArray<BrepFaceId>>());
        }
    }

    [Test]
    public async Task Should_cancel_before_publishing_either_imprinted_operand()
    {
        var (first, second) = IntersectBodyFacesTests.Operands("corner");
        await Assert.That(() => first.ImprintBoth(second, 1e-5, new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => first.ImprintBoth(second, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(first.Faces.Length).IsEqualTo(6);
        await Assert.That(second.Faces.Length).IsEqualTo(6);
    }
}
