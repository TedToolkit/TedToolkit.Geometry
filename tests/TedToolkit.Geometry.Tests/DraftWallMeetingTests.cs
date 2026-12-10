// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore/tests/issue_1449_taper_corner_rules.rs::walls_meeting_across_the_offset_method_are_refused_where_they_meet.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class DraftWallMeetingTests
{
    /// <summary>Reports the first draft-wall meeting in the native profile and in a properly rotated and translated copy.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_interior_contact_with_the_opposite_wall(bool mapped)
    {
        try
        {
            _ = CreateTaper(45, mapped);
            throw new InvalidOperationException("The notch wall reaches the opposite wall during the draft.");
        }
        catch (ExtrusionCornerException refusal)
        {
            var p = refusal.Corner;
            var x = mapped ? p.Y - 3 : p.X;
            var y = mapped ? 7 - p.X : p.Y;
            var z = mapped ? p.Z - 2 : p.Z;
            await Assert.That(refusal.Reason).IsEqualTo(ExtrusionCornerRefusal.WallCloses);
            await Assert.That(Math.Abs(x - z)).IsLessThanOrEqualTo(1e-5);
            await Assert.That(z).IsGreaterThan(0).And.IsLessThan(.3);
            await Assert.That(y).IsGreaterThan(0).And.IsLessThan(.875);

            // Intersection of the two translated notch tangents with the opposite plane.
            await Assert.That(z).IsEqualTo(.16388468370112685).Within(1e-8);
            await Assert.That(y).IsEqualTo(.6948504692316284).Within(1e-8);
        }
    }

    /// <summary>Preserves the shallow draft that stops short of the opposite wall.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_the_manifold_body_when_the_notch_stops_short(bool mapped)
    {
        var body = CreateTaper(20, mapped);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((10, 22, 14, 10));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(1.95573127338887).Within(1e-8);
        BrepConverter.ToRecordWithRadialUses(body).ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static Brep CreateTaper(double degrees, bool mapped)
    {
        var notch = P(.83, .875);
        ICurve3d[] profile =
        [
            new LineSegment3d(P(0, 0), P(3.5, 0)),
            new LineSegment3d(P(3.5, 0), P(3.5, .94)),
            new LineSegment3d(P(3.5, .94), notch),
            new BSplineCurve(2, [notch, P(1.9, 1.465), P(2.8, 3)], [0, 0, 0, 1, 1, 1]),
            new LineSegment3d(P(2.8, 3), P(0, 3)),
            new LineSegment3d(P(0, 3), P(0, 0)),
        ];
        return BrepPrimitives.CreateExtrusion(profile, new(0, 0, 1), .3, new(degrees, CurveOffsetCorner.LinearExtension),
            capEnds: true, modelTolerance: 1e-5);

        Point3d P(double x, double y) => mapped ? new(7 - y, 3 + x, 2) : new(x, y, 0);
    }
}
