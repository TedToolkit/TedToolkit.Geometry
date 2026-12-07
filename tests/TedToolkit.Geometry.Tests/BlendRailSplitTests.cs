using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendRailSplitTests
{
    private const double SpatialTolerance = 2e-9;
    private const double RailTolerance = 9e-8;

    [Test]
    [Arguments("straight")]
    [Arguments("curved")]
    [Arguments("reverse-line")]
    public async Task Should_match_the_pinned_rail_partition_and_keep_each_incident_trim(string key)
    {
        var native = (await ReadReference())[key];
        var (source, rail) = CreateSource(key);
        var original = source.GetEdge(rail);
        var (stitched, candidates) = CreateCandidates(original, key);
        var originalUses = source.GetRadialEdgeUses(rail).ToArray();
        await Assert.That(source.TrySplitBlendRailAtStitchedEdges(rail, stitched, candidates, out var result)).IsTrue();
        await Assert.That(result!.Pieces.Length).IsEqualTo((int)native[0]);
        var resultBody = result.Body;
        await Assert.That(result.Pieces[0].Rail).IsEqualTo(rail);
        await Assert.That(resultBody.Edges.Length).IsEqualTo(source.Edges.Length + result.Pieces.Length - 1);
        await Assert.That(resultBody.Vertices.Length).IsEqualTo(source.Vertices.Length + result.Pieces.Length - 1);
        await Assert.That(resultBody.CheckTopology()).IsEmpty();
        await Assert.That(resultBody.IsManifoldSolid).IsTrue();
        await Assert.That(resultBody.GetVolume(1e-9)).IsEqualTo(source.GetVolume(1e-9)).Within(1e-8);

        var (record, _) = BrepConverter.ToRecordWithOrder(resultBody, splitTouchingSolids: false);
        var text = JsonSerializer.Serialize(record);
        var roundTripRecord = JsonSerializer.Deserialize<BrepRecord>(text)!;
        var restored = BrepConverter.ToKernel(roundTripRecord, validateTopology: true);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(roundTripRecord, new BrepTessellationOptions(.01)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        var previous = original.StartVertex;
        for (var i = 0; i < result.Pieces.Length; i++)
        {
            var row = native[(2 + 18 * i)..(2 + 18 * (i + 1))];
            var mapped = result.Pieces[i];
            var piece = restored.GetEdge(mapped.Rail);
            await Assert.That(mapped.StitchedEdge).IsEqualTo(new BrepEdgeId(2 - i));
            await Assert.That(mapped.IsStitchedEdgeReversed).IsEqualTo(key == "reverse-line" && i == 1);
            await Assert.That(piece.Interval.Min).IsEqualTo(row[0]).Within(2e-12);
            await Assert.That(piece.Interval.Max).IsEqualTo(row[1]).Within(2e-12);
            await Assert.That(piece.StartVertex).IsEqualTo(previous);
            previous = piece.EndVertex;
            await Assert.That(piece.Tolerance).IsEqualTo(row[9]);
            await ComparePoint(restored.GetVertex(piece.StartVertex!.Value).Point, new(row[2], row[3], 2));
            await ComparePoint(restored.GetVertex(piece.EndVertex!.Value).Point, new(row[4], row[5], 2));
            await ComparePoint(piece.Curve.Evaluate(piece.Interval.Midpoint), new(row[6], row[7], 2));
            if (i + 1 < result.Pieces.Length)
                await Assert.That(restored.GetVertex(piece.EndVertex.Value).Tolerance).IsEqualTo(row[8]);

            var originalCycle = resultBody.GetRadialEdgeUses(mapped.Rail).ToArray();
            await Assert.That(originalCycle.Select(use => (use.Face, use.IsUpper, use.LoopIndex))
                .SequenceEqual(originalUses.Select(use => (use.Face, use.IsUpper, use.LoopIndex)))).IsTrue();
            var radial = restored.GetRadialEdgeUses(mapped.Rail).ToArray();
            await Assert.That(radial).IsEquivalentTo(originalCycle);
            foreach (var occurrence in radial)
            {
                var before = originalUses.Single(use => use.Face == occurrence.Face);
                var face = restored.GetFace(occurrence.Face);
                var authored = source.GetLoop(face.Loops[before.LoopIndex]).GetTrim(before.TrimIndex);
                var retained = restored.GetLoop(face.Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex);
                await Assert.That(retained.IsReversed).IsEqualTo(authored.IsReversed);
                await Assert.That(retained.ParameterCurve.DomainStart).IsEqualTo(row[10]).Within(2e-12);
                await Assert.That(retained.ParameterCurve.DomainEnd).IsEqualTo(row[11]).Within(2e-12);
                await Assert.That(retained.ParameterCurve.DomainStart).IsEqualTo(row[14]).Within(2e-12);
                await Assert.That(retained.ParameterCurve.DomainEnd).IsEqualTo(row[15]).Within(2e-12);

                foreach (var f in new[] { 0d, .29, .5, .73, 1d })
                {
                    var t = piece.Interval.Evaluate(f);
                    var uv = retained.ParameterCurve.Evaluate(t);
                    await ComparePoint(uv, authored.ParameterCurve.Evaluate(t));
                    await ComparePoint(face.Surface.Evaluate(uv.X, uv.Y), piece.Curve.Evaluate(t));
                }
            }
        }
        await Assert.That(previous).IsEqualTo(original.EndVertex);
        await Assert.That(source.GetEdge(rail)).IsEqualTo(original);
        await Assert.That(source.GetRadialEdgeUses(rail).SequenceEqual(originalUses)).IsTrue();
    }

    [Test]
    [Arguments("before-gap")]
    [Arguments("whole")]
    [Arguments("deviating")]
    [Arguments("duplicate")]
    public async Task Should_agree_with_the_native_no_split_decision(string key)
    {
        var native = (await ReadReference())[key];
        var (source, rail) = CreateSource("straight");
        var original = source.GetEdge(rail);
        var (stitched, candidates) = CreateCandidates(original, key);
        await Assert.That(source.TrySplitBlendRailAtStitchedEdges(rail, stitched, candidates, out var rejected))
            .IsEqualTo(native[0] > 0);
        await Assert.That(rejected).IsNull();
        await Assert.That(source.GetEdge(rail)).IsEqualTo(original);
        await Assert.That(source.CheckTopology()).IsEmpty();
    }

    private static (Brep Body, BrepEdgeId Rail) CreateSource(string key)
    {
        var a = new Point3d(0, 0, 0);
        var b = new Point3d(8, 0, 0);
        var c = new Point3d(8, 4, 0);
        var d = new Point3d(0, 4, 0);
        var curved = key == "curved";
        var rail = curved ? new BSplineCurve(2, [a, new(4, 1, 0), b], [2, 2, 2, 10, 10, 10])
            : new BSplineCurve(1, [a, b], [2, 2, 10, 10]);
        var body = BrepPrimitives.CreateLinearSweep([rail, Line(b, c), Line(c, d), Line(d, a)], new(0, 0, 1), 2);
        var start = new Point3d(0, 0, 2);
        var end = new Point3d(8, 0, 2);
        BrepEdgeId id = new(Enumerable.Range(0, body.Edges.Length).Single(i =>
        {
            var edge = body.GetEdge(new(i));
            return HasEnds(edge.StartVertex, edge.EndVertex) || HasEnds(edge.EndVertex, edge.StartVertex);
        }));
        var edges = body.Edges.ToArray();
        var original = edges[id.Index];
        var reverse = !HasEnds(original.StartVertex, original.EndVertex);
        var domain = key == "reverse-line" ? new ParameterInterval(0, 1) : new ParameterInterval(2, 10);
        var controls = rail.ControlPoints.ToArray().Select(p => p.Along(new(0, 0, 1), 2)).ToArray();
        edges[id.Index] = original with
        {
            Tolerance = RailTolerance,
            Interval = domain,
            Curve = key == "reverse-line" ? new LineSegment3d(start, end) : new BSplineCurve(rail.Degree, controls, rail.Knots),
            StartVertex = reverse ? original.EndVertex : original.StartVertex,
            EndVertex = reverse ? original.StartVertex : original.EndVertex,
            CurveLabel = null,
        };
        var loops = body.Loops.ToArray();
        foreach (var use in body.GetRadialEdgeUses(id))
        {
            var loopId = body.GetFace(use.Face).Loops[use.LoopIndex];
            var old = loops[loopId.Index];
            var trims = Enumerable.Range(0, old.TrimCount).Select(old.GetTrim).ToArray();
            var trim = trims[use.TrimIndex];
            var uv = trim.ParameterCurve;
            var exact = BrepCurveGeometry.ReadExactAffineSpline(uv, new(uv.DomainStart, uv.DomainEnd))
                ?? throw new InvalidOperationException("The sweep has an explicit spline trim.");
            trims[use.TrimIndex] = trim with
            {
                ParameterCurve = (reverse ? exact.Reverse() : exact).Reparameterize(domain),
                IsReversed = trim.IsReversed ^ reverse,
            };
            loops[loopId.Index] = new(trims);
        }
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < radial.Length; i++)
        {
            var cycle = body.GetRadialEdgeUses(new(i)).ToArray();
            Array.Reverse(cycle);
            if (i == id.Index && reverse)
                for (var j = 0; j < cycle.Length; j++)
                    cycle[j] = cycle[j] with { IsUpper = !cycle[j].IsUpper };
            radial[i] = cycle;
        }
        return (new(body.Vertices.ToArray(), edges, loops, body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), radial, tolerance: body.Tolerance), id);

        bool HasEnds(BrepVertexId? from, BrepVertexId? to) => from is { } first && to is { } last &&
            body.GetVertex(first).Point.OffsetFrom(start).Length < SpatialTolerance &&
            body.GetVertex(last).Point.OffsetFrom(end).Length < SpatialTolerance;

        static BSplineCurve Line(Point3d from, Point3d to) => new LineSegment3d(from, to).ToBSplineCurve();
    }

    private static (Brep Body, BrepEdgeId[] Candidates) CreateCandidates(BrepEdge source, string key)
    {
        var a = source.Interval.Min;
        var b = source.Interval.Evaluate(.25);
        var c = source.Interval.Evaluate(.625);
        var d = source.Interval.Max;
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        Add(source.Curve, c, d);
        if (key == "reverse-line")
            Add(new LineSegment3d(source.Curve.Evaluate(c), source.Curve.Evaluate(b)), 0, 1);
        else if (key == "deviating")
        {
            var p = source.Curve.Evaluate(b);
            var q = source.Curve.Evaluate(c);
            Add(new BSplineCurve(2, [p, new((p.X + q.X) / 2, .125, p.Z), q], [b, b, b, c, c, c]), b, c);
        }
        else
            Add(source.Curve, key == "before-gap" ? b + (c - b) / 16 : b, c);
        Add(source.Curve, a, b);
        if (key == "whole")
            Add(source.Curve, a, d);
        if (key == "duplicate")
            Add(source.Curve, b, c);

        var ids = Enumerable.Range(0, edges.Count).Select(i => new BrepEdgeId(i)).ToArray();
        var shells = ids.Select(id => new BrepShell(new(0), [], [id])).ToArray();
        return (new(vertices.ToArray(), edges.ToArray(), [], [], shells,
            [new(true, Enumerable.Range(0, shells.Length).Select(i => new BrepShellId(i)).ToArray())]), ids);

        void Add(ICurve3d curve, double lo, double hi)
        {
            var start = new BrepVertexId(vertices.Count);
            vertices.Add(new(curve.Evaluate(lo)));
            var end = new BrepVertexId(vertices.Count);
            vertices.Add(new(curve.Evaluate(hi)));
            edges.Add(new(curve, new(lo, hi), start, end) { Tolerance = 1e-7 });
        }
    }

    private static async Task ComparePoint(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(SpatialTolerance).Because($"{actual} vs {expected}");

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("blend_rail_splits", "TEDTOOLKIT_BLEND_RAIL_SPLITS_REFERENCE");
}
