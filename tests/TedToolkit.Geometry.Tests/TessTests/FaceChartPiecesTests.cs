using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class FaceChartPiecesTests
{
    [Test]
    [Arguments("cross", 0d)]
    [Arguments("junction", 0d)]
    [Arguments("boundary-only", 0d)]
    [Arguments("untouched-hole", 0d)]
    [Arguments("flat-disc", 0d)]
    [Arguments("ellipse-chart", 0d)]
    [Arguments("thin-ring", 0d)]
    [Arguments("two-collars", 0d)]
    [Arguments("overlapping-collars", 0d)]
    [Arguments("concave-refusal", 0d)]
    [Arguments("cross", 4398046511104d)]
    [Arguments("untouched-hole", 4398046511104d)]
    public async Task Should_match_native_cut_segments_and_ordered_patch_rings(string name, double translation)
    {
        var observations = await SolidCoreReference.ReadObservations("trimmed_face_pieces", "TEDTOOLKIT_TRIMMED_FACE_PIECES_REFERENCE");
        var row = observations[name];
        var index = 0;
        var scale = new Vector2d(Next(), Next());
        var seed = Next();
        var flat = ReadInt() == 1;
        var count = ReadInt();
        var boundary = new List<Point2d>(count);
        for (var i = 0; i < count; i++)
            boundary.Add(new(Next(), Next()));
        var loops = new int[ReadInt()][];
        for (var i = 0; i < loops.Length; i++)
            loops[i] = Enumerable.Range(ReadInt(), ReadInt()).ToArray();
        var manual = ReadSegments();
        var expectedSegments = ReadSegments();

        var segments = manual ?? FaceChartCollars.Create(boundary, loops, scale, seed, flat);

        await Assert.That(segments?.Length ?? -1).IsEqualTo(expectedSegments?.Length ?? -1);
        if (segments is null || expectedSegments is null)
            return;
        for (var i = 0; i < segments.Length; i++)
        {
            await CompareEnd(segments[i].Start, expectedSegments[i].Start);
            await CompareEnd(segments[i].End, expectedSegments[i].End);
            await Assert.That(segments[i].Count).IsEqualTo(expectedSegments[i].Count);
        }

        var shiftedBoundary = boundary.Select(Translate).ToArray();
        var shiftedSegments = Array.ConvertAll(segments, s => s with { Start = TranslateEnd(s.Start), End = TranslateEnd(s.End) });
        var layout = FaceChartPieces.Cut(shiftedBoundary, loops, shiftedSegments, scale, (_, _, a, b) => (double.IsFinite(a), double.IsFinite(b)) switch
        {
            (true, false) => [.25, .625],
            (false, true) => [.375, .75],
            _ => [.5],
        });

        await Assert.That(layout?.CutPoints.Length ?? -1).IsEqualTo(ReadInt());
        if (layout is null)
            return;
        foreach (var p in layout.CutPoints)
        {
            await Assert.That(p.X).IsEqualTo(Next() + translation).Within(2e-13);
            await Assert.That(p.Y).IsEqualTo(Next() - translation).Within(2e-13);
        }
        await Assert.That(layout.Pieces.Length).IsEqualTo(ReadInt());
        var edges = new Dictionary<(int A, int B), int>();
        Point2d[] points = [.. shiftedBoundary, .. layout.CutPoints];
        var area = 0d;
        foreach (var piece in layout.Pieces)
        {
            await CompareRing(piece.Ring);
            var outer = Area(piece.Ring);
            await Assert.That(outer).IsGreaterThan(0);
            area += outer;
            await Assert.That(piece.Holes.Length).IsEqualTo(ReadInt());
            foreach (var hole in piece.Holes)
            {
                await CompareRing(hole);
                var inner = Area(hole);
                await Assert.That(inner).IsLessThan(0);
                area += inner;
            }
        }
        await Assert.That(area).IsEqualTo(loops.Sum(Area)).Within(1e-10);
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
            {
                var (a, b) = (loop[i], loop[(i + 1) % loop.Length]);
                await Assert.That(edges.GetValueOrDefault((a, b))).IsEqualTo(1);
                edges.Remove((a, b));
            }
        foreach (var (side, uses) in edges)
        {
            await Assert.That(uses).IsEqualTo(1);
            await Assert.That(edges.GetValueOrDefault((side.B, side.A))).IsEqualTo(1);
        }
        await Assert.That(index).IsEqualTo(row.Length);

        int ReadInt() => (int)Next();
        double Next() => row[index++];
        Point2d Translate(Point2d p) => new(p.X + translation, p.Y - translation);
        FaceChartPieces.End TranslateEnd(FaceChartPieces.End end) => end.Kind == FaceChartPieces.EndKind.Boundary
            ? end : end with { Location = Translate(end.Location) };

        FaceChartPieces.Segment[]? ReadSegments()
        {
            var length = ReadInt();
            if (length < 0)
                return null;
            var result = new FaceChartPieces.Segment[length];
            for (var i = 0; i < length; i++)
            {
                var a = ReadEnd();
                var b = ReadEnd();
                var count = ReadInt();
                result[i] = new(a, b, count < 0 ? null : count);
            }
            return result;
        }

        FaceChartPieces.End ReadEnd() => new((FaceChartPieces.EndKind)ReadInt(), ReadInt(), new(Next(), Next()));

        async Task CompareRing(int[] ring)
        {
            await Assert.That(ring.Length).IsEqualTo(ReadInt());
            for (var i = 0; i < ring.Length; i++)
            {
                var edge = (ring[i], ring[(i + 1) % ring.Length]);
                await Assert.That(ring[i]).IsEqualTo(ReadInt());
                edges[edge] = edges.GetValueOrDefault(edge) + 1;
            }
        }

        double Area(int[] ring)
        {
            var twice = 0d;
            var origin = points[ring[0]];
            for (var i = 0; i < ring.Length; i++)
            {
                var (p, q) = (points[ring[i]].OffsetFrom(origin), points[ring[(i + 1) % ring.Length]].OffsetFrom(origin));
                twice += p.X * q.Y - p.Y * q.X;
            }
            return .5 * twice;
        }
    }

    [Test]
    public async Task Should_tile_the_public_disc_with_shared_butterfly_cuts()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2));
        var options = new BrepTessellationOptions(.015, maximumEdgeLength: .9) { UseStructuredFaceGrids = true };

        var mesh = BrepTessellator.TessellateAll(record, options);

        var edge = mesh.EdgeVertices.Single();
        var boundary = edge.ToHashSet();
        var rim = edge.Select(i => mesh.Vertices[i]).ToArray();
        var interior = mesh.Vertices.Where((_, i) => !boundary.Contains(i)).ToArray();
        var max = rim.Max(p => p.X + p.Y);
        var supports = rim.Where(p => p.X + p.Y >= max - 1e-12).ToArray();
        await Assert.That(interior.Any(p => supports.Any(q =>
            double.Hypot(p.X - .5 * q.X, p.Y - .5 * q.Y) < 1e-12))).IsTrue();
        var boundaryArea = 0d;
        for (var i = 1; i < rim.Length; i++)
            boundaryArea += .5 * (rim[i - 1].X * rim[i].Y - rim[i - 1].Y * rim[i].X);
        var measure = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measure.Area).IsEqualTo(Math.Abs(boundaryArea)).Within(1e-10);
        await Assert.That(measure.OpenEdges).IsEqualTo(edge.Length - 1);
        await Assert.That(measure.InvalidEdges).IsEqualTo(0);
    }

    private static async Task CompareEnd(FaceChartPieces.End actual, FaceChartPieces.End expected)
    {
        await Assert.That(actual.Kind).IsEqualTo(expected.Kind);
        await Assert.That(actual.Index).IsEqualTo(expected.Index);
        await Assert.That(actual.Location.X).IsEqualTo(expected.Location.X).Within(2e-13);
        await Assert.That(actual.Location.Y).IsEqualTo(expected.Location.Y).Within(2e-13);
    }
}
