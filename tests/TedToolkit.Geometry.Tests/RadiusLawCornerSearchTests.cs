// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the searches performed on the WR-685 peak and the four native failure stages.

namespace TedToolkit.Geometry.Tests;

internal sealed class RadiusLawCornerSearchTests
{
    [Test]
    public async Task Should_find_the_wr685_peak_edge_and_orient_the_section_on_both_sides()
    {
        var observations = await SolidCoreReference.ReadObservations("radius_law_corners", "TEDTOOLKIT_RADIUS_LAW_CORNERS_SOLIDCORE_REFERENCE");
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var guide = box.ClosestEdgeTo(new(10,10,30))!.Value.Edge!.Value;
        await Assert.That(ExactRoundBuilder.TryRoundEdgeWithRadiusStations(box, guide, [new(0,2),new(.5,3),new(1,2)],
            out var rounded, 1e-7)).IsTrue();
        var body = rounded!;
        var peak = observations["peak"];
        await Assert.That((body.Vertices.Length, body.Edges.Length, body.Faces.Length)).IsEqualTo(((int)peak[0], (int)peak[1], (int)peak[2]));
        var bands = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => body.GetFace(id).Surface.DegreeU == 2).ToArray();
        await Assert.That(bands.Length).IsEqualTo(2);
        await Assert.That(body.TryLocateRadiusLawCorner(0, bands[0], bands[1], 1e-7, out var found, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        var corner = found!;
        await Assert.That(corner.SharedEdge).IsEqualTo(body.GetFaceEdgeIds(bands[0]).Intersect(body.GetFaceEdgeIds(bands[1])).Single());
        var edge = body.GetEdge(corner.SharedEdge);
        var section = BrepCurveGeometry.ToBoundedSpline(edge, 0).Reverse();
        await Assert.That(corner.Tolerance).IsEqualTo(Math.Max(1e-7, edge.Tolerance));
        foreach (var band in bands)
        {
            await Assert.That(corner.TryPrepareSide(body, band, section, out var chosen, out var oriented, out refusal)).IsTrue();
            await Assert.That(refusal).IsNull();
            await Assert.That(chosen!.Value).IsEqualTo(corner.SharedEdge);
            var curve = oriented!;
            await Assert.That(ReferenceEquals(curve, section)).IsFalse();
            for (var i = 0; i <= 4; i++)
            {
                var p = curve.Evaluate(curve.DomainStart + (curve.DomainEnd - curve.DomainStart) * i / 4);
                await Assert.That(p.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d))).Length).IsLessThan(1e-8);
            }
        }
    }

    [Test]
    public async Task Should_distinguish_the_four_missing_objects_and_trace_the_actual_crossing()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var sides = box.GetRadialEdgeUses(new(0)).ToArray().Select(use => use.Face).ToArray();
        var opposite = Enumerable.Range(0, box.Faces.Length).Select(i => new BrepFaceId(i))
            .First(id => !box.GetFaceEdgeIds(sides[0]).Intersect(box.GetFaceEdgeIds(id)).Any());
        await Assert.That(box.TryLocateRadiusLawCorner(3, sides[0], opposite, .125, out var located, out var failed)).IsFalse();
        await Assert.That(located).IsNull();
        await Assert.That(failed!.Value).IsEqualTo(new RadiusLawCornerNotFound(3, RadiusLawCornerSearch.SharedEdge));
        await Assert.That(box.TryLocateRadiusLawCorner(3, sides[0], sides[1], .125, out located, out failed)).IsTrue();
        var corner = located!;
        var flat = Chart(corner.Start, corner.End, new(1,0,0));
        var upright = Chart(corner.Start, corner.End, new(0,0,1));
        await Assert.That(corner.TryFindPeakCrossing(flat, upright, out var section, out failed)).IsTrue();
        await Assert.That(failed).IsNull();
        var crossing = section!;
        await Assert.That(crossing.Evaluate(crossing.DomainStart).OffsetFrom(corner.Start).Length).IsLessThan(1e-12);
        await Assert.That(crossing.Evaluate(crossing.DomainEnd).OffsetFrom(corner.End).Length).IsLessThan(1e-12);
        var apart = Chart(corner.Start.Along(new(0,0,1), 2), corner.End.Along(new(0,0,1), 2), new(1,0,0));
        await Assert.That(corner.TryFindPeakCrossing(flat, apart, out section, out failed)).IsFalse();
        await Assert.That(section).IsNull();
        await Assert.That(failed!.Value).IsEqualTo(new RadiusLawCornerNotFound(3, RadiusLawCornerSearch.Crossing));
        await Assert.That(corner.TryPrepareSide(box, opposite, crossing, out var id, out var side, out failed)).IsFalse();
        await Assert.That(id).IsNull();
        await Assert.That(side).IsNull();
        await Assert.That(failed!.Value).IsEqualTo(new RadiusLawCornerNotFound(3, RadiusLawCornerSearch.CornerEdge));
        var atLimit = OffsetSection(.125);
        await Assert.That(corner.TryPrepareSide(box, sides[0], atLimit, out id, out side, out failed)).IsTrue();
        await Assert.That(id!.Value).IsEqualTo(corner.SharedEdge);
        await Assert.That(ReferenceEquals(side, atLimit)).IsFalse();
        await Assert.That(corner.TryPrepareSide(box, sides[0], OffsetSection(Math.BitIncrement(.125)), out id, out side, out failed)).IsFalse();
        await Assert.That(id).IsNull();
        await Assert.That(side).IsNull();
        await Assert.That(failed!.Value).IsEqualTo(new RadiusLawCornerNotFound(3, RadiusLawCornerSearch.CurveBetweenEnds));
        // Its length rounds to exactly .125, but the native squared distance exceeds .125 squared.
        var diagonal = new Vector3d(.125, 0, .125 * 1.1e-8);
        var justOutside = new LineSegment3d(corner.Start.Along(diagonal, 1), corner.End.Along(diagonal, 1)).ToBSplineCurve();
        await Assert.That(corner.TryPrepareSide(box, sides[0], justOutside, out _, out _, out failed)).IsFalse();
        await Assert.That(failed!.Value).IsEqualTo(new RadiusLawCornerNotFound(3, RadiusLawCornerSearch.CurveBetweenEnds));

        BSplineCurve OffsetSection(double offset) => new LineSegment3d(corner.Start.Along(new(1,0,0), offset),
            corner.End.Along(new(1,0,0), offset)).ToBSplineCurve();
    }

    private static BSplineSurface Chart(Point3d from, Point3d to, Vector3d across) => new(1, 1,
        [from.Along(across,-1), from.Along(across,1), to.Along(across,-1), to.Along(across,1)], [0,0,1,1], [0,0,1,1]);
}
