// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports solidcore-forms/src/form_clearance/tests.rs::{the_rim_of_a_single_round_sheet_is_seen,
// the_corner_of_a_trimmed_face_is_seen_to_a_hair}.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormContourPullParityTests
{
    [Test]
    [Arguments(26d, 0d, true)]
    [Arguments(26d, 1.4, true)]
    [Arguments(25.98, 0d, false)]
    [Arguments(25.3, 0d, false)]
    public async Task Should_judge_a_standing_panel_at_the_rim_between_its_face_centres(double x, double angle, bool kept)
    {
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 25);
        var (s, c) = Math.SinCos(angle);
        var panel = Grid(60, 4, (u, v) => new(c * x - s * u, s * x + c * u, v));
        var found = Ask(disk, panel);
        await Assert.That(found.Answer).IsEqualTo(kept ? FormClearanceAnswer.Kept : FormClearanceAnswer.Broken);
        await Assert.That(found.Cells < 1000).IsTrue();
        if (!kept)
            await Assert.That(found.Least?.Distance < .995).IsTrue();
    }

    [Test]
    [Arguments(1d, true)]
    [Arguments(.9, false)]
    public async Task Should_see_the_interior_of_the_disk_when_the_panel_overhangs_it(double z, bool kept)
    {
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 25);
        var panel = Grid(10, 4, (u, v) => new(24 + u, v, z));
        var found = Ask(disk, panel);
        await Assert.That(found.Answer).IsEqualTo(kept ? FormClearanceAnswer.Kept : FormClearanceAnswer.Broken);
        await Assert.That(found.Least?.Distance ?? 0).IsEqualTo(z).Within(1e-7);
    }

    [Test]
    [Arguments(1d, true)]
    [Arguments(.9955, true)]
    [Arguments(.9951, true)]
    [Arguments(.9949, false)]
    public async Task Should_measure_the_corner_of_a_trimmed_plane_to_a_tenth_of_a_micron(double distance, bool kept)
    {
        Point3d a = new(-10, -10, 0), b = new(10, -10, 0), c = new(10, 10, 0), d = new(-10, 10, 0);
        var sheet = BrepPrimitives.CreatePlanarFaces(
            [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)]);
        var outward = new Vector3d(1, 1, 1).Divide(Math.Sqrt(3));
        var along = new Vector3d(1, -1, 0).Divide(Math.Sqrt(2));
        var panel = Grid(6, 3, (u, v) =>
            c.Along(outward, distance).Along(along, u + .3).Along(outward.Cross(along), v + .2));
        var found = Ask(sheet, panel);
        await Assert.That(found.Answer).IsEqualTo(kept ? FormClearanceAnswer.Kept : FormClearanceAnswer.Broken);
        await Assert.That(found.Cells < 1000).IsTrue();
        if (!kept)
            await Assert.That(found.Least?.Distance < .995).IsTrue();
    }

    [Test]
    public async Task Should_clip_a_diagonal_half_of_the_support_and_keep_holes_undecided()
    {
        Point3d a = new(0, 0, 0), b = new(20, 0, 0), c = new(0, 20, 0);
        var triangle = BrepPrimitives.CreatePlanarFaces(
            [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, a)]);
        var clear = Grid(2, 4, (u, v) => new(15 + u, 15 + v, 0));
        var near = Grid(2, 4, (u, v) => new(9 + u, 9 + v, 0));
        await Assert.That(Ask(triangle, clear).Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(Ask(triangle, near).Answer).IsEqualTo(FormClearanceAnswer.Broken);

        Point3d p = new(5, 5, 0), q = new(7, 5, 0), r = new(5, 7, 0);
        var holed = BrepPrimitives.CreatePlanarFaces(
            [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, a),
             new LineSegment3d(p, r), new LineSegment3d(r, q), new LineSegment3d(q, p)]);
        var looks = 2000;
        var verdict = FormTargetPull.CheckClearance(holed, near, [0], 1, .005, ref looks);
        await Assert.That(verdict.Reason == FormClearanceReason.TargetSurface).IsTrue();
        await Assert.That(verdict.Least).IsNull();
        await Assert.That(looks).IsEqualTo(2000);
    }

    private static FormPullClearance Ask(Brep target, FormControlCage3d panel)
    {
        var looks = FormTargetPull.MaximumClearanceLooks;
        return FormTargetPull.CheckClearance(target, panel, Enumerable.Range(0, panel.Faces.Length).ToArray(), 1, .005, ref looks);
    }

    private static FormControlCage3d Grid(double size, int spans, Func<double, double, Point3d> place)
    {
        var points = new List<Point3d>();
        var faces = new List<CageQuad>();
        var row = spans + 1;
        for (var j = 0; j <= spans; j++)
        for (var i = 0; i <= spans; i++)
        {
            var k = points.Count;
            points.Add(place(size * ((double)i / spans - .5), size * ((double)j / spans - .5)));
            if (i < spans && j < spans)
                faces.Add(new(k, k + 1, k + row + 1, k + row));
        }
        return new(points.ToArray(), faces.ToArray());
    }
}
