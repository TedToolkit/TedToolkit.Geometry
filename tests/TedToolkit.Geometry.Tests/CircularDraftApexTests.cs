// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the #22149 drill point from solidcore/tests/hang_taper_extrude_past_centre.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CircularDraftApexTests
{
    private const double Radius = 1.2;
    private const double Angle = 60;
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly double Slope = Math.Tan(double.DegreesToRadians(Angle));
    private static readonly double ApexHeight = Radius / Slope;

    [Test]
    [Arguments(-1d, 5d, 3d, CurveOffsetCorner.CurveExtension)]
    [Arguments(-1d, 5d, 3d, CurveOffsetCorner.LinearExtension)]
    [Arguments(-1d, 5d, 3d, CurveOffsetCorner.Fillet)]
    [Arguments(1d, 0d, 3d, CurveOffsetCorner.CurveExtension)]
    [Arguments(-1d, 5d, 100d, CurveOffsetCorner.CurveExtension)]
    [Arguments(-1d, 5d, double.NaN, CurveOffsetCorner.CurveExtension)]
    public async Task Should_end_the_capped_drill_profile_at_the_first_apex(double sense, double startZ,
        double requestedDistance, CurveOffsetCorner corner)
    {
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, startZ)), Radius);
        var distance = double.IsNaN(requestedDistance) ? ApexHeight : requestedDistance;
        var cone = BrepPrimitives.CreateExtrusion([circle], Z.Scale(sense), distance, new(Angle, corner));

        await CheckCone(cone, circle.Evaluate(0), new(0, 0, startZ + sense * ApexHeight), ApexHeight);
    }

    [Test]
    [Arguments(0d, 1d)]
    [Arguments(.37, 1d)]
    [Arguments(-.6, -1d)]
    public async Task Should_keep_the_seam_at_the_start_of_an_authored_full_turn(double start, double sense)
    {
        var circle = new Circle3d(Frame3d.Identity.Translate(new(1, 2, 5)), Radius);
        var profile = new CircularArc3d(circle, start, start + Math.Tau);
        var body = BrepPrimitives.CreateExtrusion([profile], Z.Scale(sense), 3,
            new(Angle, CurveOffsetCorner.CurveExtension));

        await CheckCone(body, circle.Evaluate(start), new(1, 2, 5 + sense * ApexHeight), ApexHeight);
    }

    [Test]
    public async Task Should_place_the_apex_along_the_authored_circle_axis_and_clamp_it_to_the_far_end()
    {
        const double tolerance = 1e-5;
        if (!Frame3d.TryCreate(new(3, 4, 5), new(0, 1, 0), Z, out var frame))
            throw new InvalidOperationException("The circle frame is invalid.");
        var circle = new Circle3d(frame, Radius);
        var distance = (Radius - tolerance / 4) / Slope;
        var body = BrepPrimitives.CreateExtrusion([circle], frame.ZAxis.Scale(-1), distance,
            new(Angle, CurveOffsetCorner.CurveExtension), modelTolerance: tolerance);

        await CheckCone(body, circle.Evaluate(0), new(3 - distance, 4, 5), distance);
    }

    [Test]
    [Arguments(Angle)]
    [Arguments(-Angle)]
    public async Task Should_keep_the_far_rim_of_a_circle_that_does_not_close(double angle)
    {
        const double height = .25;
        var circle = new Circle3d(Frame3d.Identity, Radius);
        var body = BrepPrimitives.CreateExtrusion([circle], Z, height, new(angle));
        var farRadius = Radius - height * Math.Tan(double.DegreesToRadians(angle));
        var volume = Math.PI * height * (Radius * Radius + Radius * farRadius + farRadius * farRadius) / 3;

        await Assert.That(body.Faces.Length).IsEqualTo(3);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(volume).Within(2e-9 * volume);
        await Assert.That(body.Edges.ToArray().Count(edge => edge.StartVertex == edge.EndVertex)).IsEqualTo(2);
    }

    [Test]
    public async Task Should_keep_the_existing_refusal_for_a_partial_circle_profile()
    {
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, 5)), Radius);
        var quarter = new CircularArc3d(circle, 0, Math.PI / 2);
        await Assert.That(() => BrepPrimitives.CreateExtrusion([quarter], Z.Scale(-1), 3,
            new(Angle, CurveOffsetCorner.CurveExtension), capEnds: false)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_a_nearly_full_turn_on_the_existing_arc_path_when_the_endpoints_fit_the_loop_tolerance()
    {
        const double gapTolerance = 2e-4;
        var circle = new Circle3d(Frame3d.Identity, Radius);
        var profile = new CircularArc3d(circle, 0, Math.Tau - 1e-4);
        await Assert.That(SweepPathQueries.CompareClosedLoop([profile], gapTolerance)).IsEqualTo(ToleranceVerdict.Yes);
        await Assert.That(() => BrepPrimitives.CreateExtrusion([profile], Z, 3,
            new(Angle, CurveOffsetCorner.CurveExtension), loopGapTolerance: gapTolerance)).Throws<ExtrusionCornerException>();
    }

    [Test]
    public async Task Should_complete_a_near_turn_only_when_its_gap_fits_both_tolerances()
    {
        const double modelTolerance = 1e-5;
        const double tighterTolerance = 4e-6;
        const double loopTolerance = 8e-6;
        const double start = .37;
        const double missing = 5e-6;
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, 5)), Radius);
        var profile = new CircularArc3d(circle, start, start + Math.Tau - missing);
        var rim = circle.Evaluate(start);
        var end = circle.Evaluate(profile.EndAngleRadians);
        var gap = end.OffsetFrom(rim).Length;
        var middleOfGap = circle.Evaluate(profile.EndAngleRadians + missing / 2);
        var completion = Math.Min(middleOfGap.OffsetFrom(rim).Length, middleOfGap.OffsetFrom(end).Length);
        await Assert.That(gap).IsEqualTo(6e-6).Within(1e-12);
        await Assert.That(completion).IsEqualTo(3e-6).Within(1e-12);
        await Assert.That(SweepPathQueries.CompareClosedLoop([profile], loopTolerance)).IsEqualTo(ToleranceVerdict.Yes);

        var draft = new ExtrusionDraft(Angle, CurveOffsetCorner.CurveExtension);
        var body = BrepPrimitives.CreateExtrusion([profile], Z.Scale(-1), 3, draft,
            modelTolerance: modelTolerance, loopGapTolerance: loopTolerance);
        await CheckCone(body, rim, new(0, 0, 5 - ApexHeight), ApexHeight);
        await Assert.That(body.Tolerance).IsEqualTo(modelTolerance);
        await Assert.That(() => BrepPrimitives.CreateExtrusion([profile], Z.Scale(-1), 3, draft,
            modelTolerance: tighterTolerance, loopGapTolerance: loopTolerance)).Throws<ExtrusionCornerException>();
        await Assert.That(() => BrepPrimitives.CreateExtrusion([profile], Z.Scale(-1), 3, draft,
            modelTolerance: modelTolerance, loopGapTolerance: tighterTolerance)).Throws<ArgumentException>();
    }

    private static async Task CheckCone(Brep body, Point3d expectedRim, Point3d expectedApex, double apexHeight)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((2, 2, 2));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var volume = Math.PI * Radius * Radius * apexHeight / 3;
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(volume).Within(2e-9 * volume);

        var side = record.Faces.Single(face => face.SurfaceLabel is ConeSurfaceRecord);
        var trims = record.Loops[side.Loops.Single()].Trims;
        var tip = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
        await Assert.That(body.GetVertex(new(tip)).Point.OffsetFrom(expectedApex).Length).IsLessThanOrEqualTo(1e-12);
        var rim = record.Edges.Single(edge => edge.StartVertex == edge.EndVertex);
        await Assert.That(body.GetVertex(new(rim.StartVertex!.Value)).Point.OffsetFrom(expectedRim).Length)
            .IsLessThanOrEqualTo(1e-12);
        var seamIndex = record.Edges.IndexOf(record.Edges.Single(edge => edge.StartVertex != edge.EndVertex));
        var seam = trims.Where(trim => trim.Edge == seamIndex).ToArray();
        await Assert.That(seam.Length).IsEqualTo(2);
        await Assert.That(seam[0].IsReversed).IsNotEqualTo(seam[1].IsReversed);
        await Assert.That(record.Edges.All(edge => edge.Uses is { Length: 2 })).IsTrue();
    }
}
