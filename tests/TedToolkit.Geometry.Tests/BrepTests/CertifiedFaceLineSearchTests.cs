using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class CertifiedFaceLineSearchTests
{
    [Test]
    public async Task Should_preserve_the_two_pinned_box_crossings_after_record_exchange()
    {
        var native = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))["line-box"];
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var line = new Line3d(new(5, 5, 5), new(1, 0, 0));
        var crossings = new List<SplineLineIntersectionCertificate>();
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var result = BrepOperations.SearchCertifiedFaceLineIntersections(record, new(i), line, new(-6, 6));
            await Assert.That(result.IsComplete).IsTrue();
            crossings.AddRange(result.Crossings);
        }
        var ordered = crossings.OrderBy(crossing => crossing.LineParameter.Min).ToArray();
        await Assert.That(ordered.Length).IsEqualTo(native.Length / 4);
        for (var i = 0; i < ordered.Length; i++)
        {
            var crossing = ordered[i];
            await Assert.That(crossing.LineParameter.Contains(native[4 * i])).IsTrue();
            var expected = new Point3d(native[4 * i + 1], native[4 * i + 2], native[4 * i + 3]);
            await Assert.That(line.Evaluate(crossing.LineParameter.Midpoint).OffsetFrom(expected).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_exclude_the_hole_and_leave_crossings_on_its_trim_unresolved()
    {
        var body = MakeSheet();
        var range = new ParameterInterval(0, 4);
        var material = body.SearchCertifiedFaceLineIntersections(new(0), new(new(2, 2, 2), new(0, 0, -1)), range);
        var hole = body.SearchCertifiedFaceLineIntersections(new(0), new(new(5, 5, 2), new(0, 0, -1)), range);
        var edge = body.SearchCertifiedFaceLineIntersections(new(0), new(new(4, 5, 2), new(0, 0, -1)), range);

        await Assert.That(material.IsComplete).IsTrue();
        await Assert.That(material.Crossings.Length).IsEqualTo(1);
        await Assert.That(material.Crossings[0].LineParameter.Contains(2)).IsTrue();
        await Assert.That(hole.IsComplete).IsTrue();
        await Assert.That(hole.Crossings).IsEmpty();
        await Assert.That(edge.IsComplete).IsFalse();
        await Assert.That(edge.Crossings).IsEmpty();
        await Assert.That(edge.UnresolvedBoxes.Any(box => box.Contains(new(4, 5)))).IsTrue();
    }

    [Test]
    public async Task Should_enclose_the_two_pinned_line_hits_on_a_rational_spline_tube()
    {
        var native = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))["line-spline-tube"];
        var tube = FaceLineHitsTests.CreateSplineTube();
        var line = new Line3d(new(-20, 3, 4), new(1, 0, 0));
        var roots = new List<SplineLineIntersectionCertificate>();
        var band = new List<SplineLineBandBox>();
        for (var i = 0; i < tube.Faces.Length; i++)
        {
            var result = tube.SearchCertifiedFaceLineIntersections(new(i), line, new(14, 26));
            roots.AddRange(result.Crossings);
            var surface = tube.GetFace(new(i)).Surface;
            var enclosure = surface.EncloseLineContactBand(line, surface.ActiveSurfaceBounds, new(14, 26), .01);
            await Assert.That(enclosure.BudgetReached).IsFalse();
            band.AddRange(enclosure.CandidateBoxes);
        }
        var ordered = roots.OrderBy(root => root.LineParameter.Min).ToArray();
        await Assert.That(ordered.Length).IsEqualTo(native.Length / 4);
        for (var i = 0; i < ordered.Length; i++)
        {
            await Assert.That(ordered[i].LineParameter.Contains(native[4 * i])).IsTrue();
            var station = native[4 * i];
            await Assert.That(band.Any(box => box.FootParameters is { } feet && feet.Contains(station))).IsTrue();
        }
    }

    private static Brep MakeSheet()
    {
        var plane = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)],
            [0, 0, 10, 10], [0, 0, 10, 10]);
        var outer = Loop(new(1, 1, 0), new(9, 1, 0), new(9, 9, 0), new(1, 9, 0));
        var hole = Loop(new(4, 4, 0), new(4, 6, 0), new(6, 6, 0), new(6, 4, 0));
        return BrepPrimitives.CreateTrimmedSurfaceSheet(plane, [outer, hole]);

        static ImmutableArray<ICurve3d> Loop(Point3d a, Point3d b, Point3d c, Point3d d) =>
            [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)];
    }
}
