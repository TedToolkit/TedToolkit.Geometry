using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RawFaceSubdivisionTests
{
    [Test]
    [Arguments(false, false, false)]
    [Arguments(false, true, false)]
    [Arguments(true, false, false)]
    [Arguments(true, true, false)]
    [Arguments(false, false, true)]
    [Arguments(true, true, true)]
    public async Task Redundant_uv_knots_preserve_the_authored_edge_and_clock(bool reversed, bool swap, bool exact)
    {
        var source = SmallSquare(reversed);
        var peer = Square(-1, 2);
        if (exact)
        {
            source = source.WithTolerance(0);
            peer = peer.WithTolerance(0);
        }
        var first = swap ? peer : source;
        var second = swap ? source : peer;
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        foreach (var hit in new[] { first.IntersectBoundary(new(0), second, new(0)), first.IntersectBoundary(second) })
        {
            await Assert.That(hit.Points.Length).IsEqualTo(0);
            await Assert.That(hit.Curves.Length).IsEqualTo(4);
            var bottom = Bottom(hit).Single();
            await Assert.That(bottom.Interval).IsEqualTo(new ParameterInterval(0, 1));
            await Assert.That(bottom.IsCoincidentBoundary).IsTrue();
            foreach (var t in new[] { 0d, .125, .25, .5, .75, .875, 1 })
            {
                var point = new Point3d(reversed ? 1 - t : t, 0, 0);
                await Assert.That(bottom.Curve.Evaluate(t)).IsEqualTo(point);
                var uv = (swap ? bottom.SecondParameters : bottom.FirstParameters).Evaluate(t);
                await Assert.That(source.GetFace(new(0)).Surface.Evaluate(uv.X, uv.Y)).IsEqualTo(point);
            }
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task A_material_vertex_and_a_clipped_edge_retain_their_stations(bool swap)
    {
        var source = SmallSquare(false);
        var clipped = Polygon([new(.25,-1,0), new(.75,-1,0), new(.75,2,0), new(.25,2,0)]);
        var touching = Polygon([new(-1,-1,0), new(-.5,-1,0), new(.25,0,0), new(1.5,-1,0),
            new(2,-1,0), new(2,2,0), new(-1,2,0)]);
        foreach (var peer in new[] { clipped, touching })
        {
            await Assert.That(peer.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            var first = swap ? peer : source;
            var second = swap ? source : peer;
            var hit = first.IntersectBoundary(new(0), second, new(0));
            var intervals = Bottom(hit).Select(c => c.Interval).OrderBy(r => r.Min).ToArray();
            var expected = peer == clipped
                ? new ParameterInterval[] { new(.25, .75) }
                : [new(0, .25), new(.25, 1)];
            await Assert.That(intervals.SequenceEqual(expected)).IsTrue();
            await Assert.That(hit.Points.Length).IsEqualTo(0);
        }
    }

    private static BrepBoundaryCurve[] Bottom(BrepBoundaryIntersection hit) =>
        hit.Curves.ToArray().Where(c => Math.Abs(c.Curve.Evaluate(c.Interval.Midpoint).Y) < 1e-12).ToArray();

    private static Brep SmallSquare(bool reversed)
    {
        var record = BrepConverter.ToRecordWithRadialUses(Square(0, 1));
        var loop = record.Loops[0];
        var slot = Array.FindIndex(loop.Trims.ToArray(), t => t.Edge == 0);
        var trim = loop.Trims[slot] with
        {
            ParameterCurve = new SplineCurve2dRecord(1, [new(0, 0), new(.25, 0), new(.75, 0), new(1, 0)], [0, 0, .25, .75, 1, 1])
        };
        record = record with
        {
            Edges = record.Edges.SetItem(0, record.Edges[0] with { IsRayTraversalReversed = reversed }),
            Loops = record.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(slot, trim) })
        };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, true);
    }

    private static Brep Square(double min, double max) => BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
        [new(min, min, 0), new(min, max, 0), new(max, min, 0), new(max, max, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));

    private static Brep Polygon(Point3d[] points) => BrepPrimitives.CreatePlanarFaces(
        Enumerable.Range(0, points.Length).Select(i => (ICurve3d)new LineSegment3d(points[i], points[(i + 1) % points.Length])).ToArray());
}
