using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PeriodicFaceMergeTests
{
    private const double Tolerance = 1e-6;
    private static readonly TorusFaceLabel Torus = new(Frame3d.Identity, 5, 1, 0);

    [Test]
    [Arguments(false, false, false)]
    [Arguments(true, false, true)]
    [Arguments(false, true, true)]
    [Arguments(true, true, false)]
    public async Task Should_match_the_native_toroidal_merge_and_keep_trim_loops_valid(bool transpose, bool holed, bool retimed)
    {
        var observations = await SolidCoreReference.ReadObservations("coincident_surface_cover",
            "TEDTOOLKIT_COINCIDENT_SURFACE_COVER_REFERENCE");
        var suffix = holed ? "-hole" : "";
        var full = SurfaceSplineForm.Create(Torus, new(0, 0, Math.Tau, Math.Tau)).Spline;
        var partial = SurfaceSplineForm.Create(Torus, new(1.5 * Math.PI, 1.5 * Math.PI, 2.5 * Math.PI, 2.5 * Math.PI)).Spline;
        Point2d[] rectangle = [new(2, 3), new(3, 3), new(3, 3.5), new(2, 3.5)];
        var first = MakeSheet(full, new Bounds2d(2, 3, 3, 3.5), transpose, rectangle);
        Point2d[] outer = [new(3, 3), new(5, 3), new(5, 5), new(3.5, 5), new(3.5, 3.5), new(3, 3.5)];
        var u0 = ConicSplineForm.ParameterAtAngle(375 * Math.PI / 180);
        var u1 = ConicSplineForm.ParameterAtAngle(420 * Math.PI / 180);
        var v0 = ConicSplineForm.ParameterAtAngle(292.5 * Math.PI / 180);
        var v1 = ConicSplineForm.ParameterAtAngle(337.5 * Math.PI / 180);
        Point2d[] hole = [new(u0, v0), new(u0, v1), new(u1, v1), new(u1, v0)];
        if (retimed)
        {
            partial = partial.Reparameterize(new(-1, -1, 1, 1));
            outer = Array.ConvertAll(outer, p => new Point2d(p.X - 4, p.Y - 4));
            hole = Array.ConvertAll(hole, p => new Point2d(p.X - 4, p.Y - 4));
        }
        var second = holed ? MakeSheet(partial, null, transpose, outer, hole) : MakeSheet(partial, null, transpose, outer);
        var sewn = BrepStitcher.IntoShell([first, second], Tolerance).Body;
        await CheckGeometry(sewn, observations["torus-sewn" + suffix]);
        var shared = InternalEdges(sewn).Single();
        var record = BrepConverter.ToRecordWithRadialUses(sewn);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var merged = BrepOperations.MergeFaces(record);
        merged.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(merged, validateTopology: true);
        await CheckGeometry(result, observations["torus-merged" + suffix]);
        var seamVertex = result.Vertices.ToArray().Select((vertex, index) => (vertex.Point, Index: index))
            .Single(item => item.Point.OffsetFrom(new(6, 0, 0)).Length <= 1e-9).Index;
        await Assert.That(InternalEdges(result).Select(result.GetEdge)
            .Count(edge => edge.StartVertex?.Index == seamVertex || edge.EndVertex?.Index == seamVertex)).IsEqualTo(4);
        if (holed)
        {
            var owner = Array.FindIndex(result.Faces.ToArray(), face => face.Loops.Length == 2);
            await Assert.That(result.GetFaceLoopUvOrientation(new(owner), new(1))).IsEqualTo(BrepLoopOrientation.Clockwise);
        }

        var keep = BrepOperations.MergeFaces(record, [shared]);
        keep.ValidateTopology(requireMatchingTrimParameters: true);
        var retained = BrepConverter.ToKernel(keep, validateTopology: true);
        await CheckGeometry(retained, observations["torus-retained" + suffix]);
        var original = sewn.GetEdge(shared);
        var preserved = retained.GetEdge(InternalEdges(retained).Single());
        await Assert.That(original.Curve.Evaluate(original.Interval.Midpoint)
            .OffsetFrom(preserved.Curve.Evaluate(preserved.Interval.Midpoint)).Length).IsLessThan(1e-12);
    }

    private static async Task CheckGeometry(Brep body, double[] native)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(native[3]).Within(3e-7);
        var seams = InternalEdges(body).ToArray();
        await Assert.That(seams.Length).IsEqualTo((int)native[4]);
        var nativeEnds = new List<(Point3d Start, Point3d End)>(seams.Length);
        for (var i = 0; i < seams.Length; i++)
        {
            var j = 5 + 6 * i;
            nativeEnds.Add((new(native[j], native[j + 1], native[j + 2]), new(native[j + 3], native[j + 4], native[j + 5])));
        }
        foreach (var id in seams)
        {
            var edge = body.GetEdge(id);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses[0].Face).IsNotEqualTo(uses[1].Face);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
            var start = body.GetVertex(edge.StartVertex!.Value).Point;
            var end = body.GetVertex(edge.EndVertex!.Value).Point;
            var match = nativeEnds.FindIndex(pair => Near(start, pair.Start) && Near(end, pair.End) ||
                Near(start, pair.End) && Near(end, pair.Start));
            await Assert.That(match).IsGreaterThanOrEqualTo(0);
            nativeEnds.RemoveAt(match);
        }
        var expectedLoops = native.Skip(5 + 6 * seams.Length).Select(x => (int)x).Order();
        await Assert.That(body.Faces.ToArray().Select(face => face.Loops.Length).Order().SequenceEqual(expectedLoops)).IsTrue();

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-8;
    }

    private static IEnumerable<BrepEdgeId> InternalEdges(Brep body) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => body.GetRadialEdgeUses(id).Length == 2);

    private static Brep MakeSheet(BSplineSurface support, Bounds2d? modeled, bool transpose, params Point2d[][] outlines)
    {
        var edgeInterval = new ParameterInterval(0, 1);
        if (transpose)
        {
            support = support.SwapUV();
            modeled = modeled?.Transpose();
        }
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        foreach (var outline in outlines)
        {
            var points = transpose ? outline.Reverse().Select(p => new Point2d(p.Y, p.X)).ToArray() : outline;
            var offset = vertices.Count;
            vertices.AddRange(points.Select(p => new BrepVertex(support.Evaluate(p.X, p.Y))));
            var uses = new BrepEdgeUse[points.Length];
            for (var i = 0; i < points.Length; i++)
            {
                var j = (i + 1) % points.Length;
                var (a, b) = (points[i], points[j]);
                var variesU = a.Y == b.Y;
                var (from, to) = variesU ? (a.X, b.X) : (a.Y, b.Y);
                var range = new ParameterInterval(from, to);
                var reversed = from > to;
                var spatial = (variesU ? support.CreateIsoCurveAtV(a.Y, range) : support.CreateIsoCurveAtU(a.X, range))
                    .Reparameterize(edgeInterval);
                Point3d p = new(a.X, a.Y, 0), q = new(b.X, b.Y, 0);
                var trim = new LineSegment3d(reversed ? q : p, reversed ? p : q).ToBSplineCurve();
                uses[i] = new(new(edges.Count), reversed, trim);
                edges.Add(new(spatial, edgeInterval, new(offset + (reversed ? j : i)), new(offset + (reversed ? i : j))));
            }
            loops.Add(new(uses));
        }
        var ids = Enumerable.Range(0, loops.Count).Select(i => new BrepLoopId(i)).ToArray();
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), [new(support, ids, false, modeledDomain: modeled, surfaceLabel: Torus)],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], Tolerance);
    }
}
