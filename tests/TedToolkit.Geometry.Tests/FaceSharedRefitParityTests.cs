// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/face_cvs.rs::a_lone_panel_rebuilt_into_its_own_space_is_itself,
// sewn_panels_rebuilt_together_share_their_seam and a_panel_rebuilt_alone_holds_its_seam_or_names_it.

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceSharedRefitParityTests
{
    private const double Tolerance = 1e-7;
    private static readonly double[] Cubic = [0, 0, 0, 0, 1, 1, 1, 1];
    private static readonly double[] Retimed = [2, 2, 2, 2, 7, 7, 7, 7];

    [Test]
    public async Task Should_refit_one_free_sheet_and_return_its_bound_on_a_tolerance_miss()
    {
        var sheet = Sheet(false);
        var before = sheet.GetSplineSheetControlSurface();
        BrepFaceRefitPlan[] requests = [new(new(0), 1, 1, 1, 1)];
        var refused = sheet.RefitSplineFaces(requests, 1e-10);
        await Assert.That(refused.Body).IsNull();
        await Assert.That(refused.DeviationBounds[0]).IsGreaterThan(.1);
        var (accepted, bounds) = sheet.RefitSplineFaces(requests, refused.DeviationBounds[0]);
        var after = accepted ?? throw new InvalidOperationException();
        var surface = after.GetSplineSheetControlSurface();
        await Assert.That(surface.ControlPoints.Length).IsEqualTo(4);
        await Assert.That(bounds[0]).IsEqualTo(before.GetCertifiedDeviationBound(surface));
        await Assert.That(after.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(sheet.GetSplineSheetControlSurface()).IsSameReferenceAs(before);
    }

    [Test]
    public async Task Should_hold_a_cubic_against_its_unedited_neighbor_and_refuse_a_quadratic_space()
    {
        var source = Sewn();
        var seam = source.GetControlSeams().Single();
        var low = Lower(source);
        var high = new BrepFaceId(1 - low.Index);
        var result = source.RefitSplineFaces([new(low, 2, 3, 2, 2)], 1e-7);
        var after = result.Body ?? throw new InvalidOperationException();
        await Assert.That(after.GetFace(low).NurbsForm.ControlPointCountV).IsEqualTo(5);
        await Assert.That(after.GetFace(high)).IsSameReferenceAs(source.GetFace(high));
        await Assert.That(after.GetEdge(seam.Edge).Curve).IsSameReferenceAs(source.GetEdge(seam.Edge).Curve);
        await Assert.That(after.GetRadialEdgeUses(seam.Edge).SequenceEqual(source.GetRadialEdgeUses(seam.Edge))).IsTrue();
        await Assert.That(after.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(() => source.RefitSplineFaces([new(low, 2, 2, 2, 2)], 1))
            .Throws<NotSupportedException>().WithMessageMatching("*hold*");
    }

    [Test]
    public async Task Should_share_rows_across_different_clocks_and_certify_the_installed_faces_in_request_order()
    {
        var source = Sewn();
        var seam = source.GetControlSeams().Single().Edge;
        BrepFaceRefitPlan[] plans = [new(new(1), 2, 3, 1, 2), new(new(0), 2, 3, 1, 2)];
        var result = source.RefitSplineFaces(plans, 1e-7);
        var after = result.Body ?? throw new InvalidOperationException();
        var current = after.GetControlSeams().Single();
        await Assert.That(current.Edge).IsEqualTo(seam);
        await Assert.That(current.Match.Mismatch).IsNull();
        await Assert.That(after.GetRadialEdgeUses(seam).SequenceEqual(source.GetRadialEdgeUses(seam))).IsTrue();
        await Assert.That(after.CheckTopology().Length).IsEqualTo(0);
        for (var i = 0; i < plans.Length; i++)
        {
            var id = plans[i].Face;
            var bound = source.GetFace(id).NurbsForm.GetCertifiedDeviationBound(after.GetFace(id).NurbsForm);
            await Assert.That(result.DeviationBounds[i]).IsEqualTo(bound);
        }
        var spatial = after.GetEdge(seam);
        foreach (var use in after.GetRadialEdgeUses(seam).ToArray())
        {
            var face = after.GetFace(use.Face);
            var trim = after.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var proved = spatial.Curve.TryBoundLiftGap(trim.ParameterCurve, face.NurbsForm, out var gap, spatial.Interval,
                sufficientBound: Tolerance);
            await Assert.That(proved && gap <= Tolerance).IsTrue();
        }
        plans[0] = plans[0] with { SpansV = 3 };
        await Assert.That(() => source.RefitSplineFaces(plans, 1)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_analytic_supports_duplicate_face_ids_and_canceled_requests()
    {
        var plane = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new(0, 0, 1, 1));
        var body = Sewn();
        BrepFaceRefitPlan plan = new(new(0), 2, 3, 1, 1);
        await Assert.That(() => plane.RefitSplineFaces([plan], 1)).Throws<NotSupportedException>();
        await Assert.That(() => body.RefitSplineFaces([plan, plan], 1)).Throws<ArgumentException>();
        await Assert.That(() => body.RefitSplineFaces([plan], 1, new(true))).Throws<OperationCanceledException>();
    }

    // Retiming one panel makes the two UV curves refer to different natural clocks.
    private static Brep Sewn() => BrepStitcher.IntoShell([Sheet(false), Sheet(true)], Tolerance).Body;

    private static BrepFaceId Lower(Brep body) =>
        new(Enumerable.Range(0, body.Faces.Length).Single(face => body.Faces[face].NurbsForm.ControlPoints[0].Y == 0));

    private static Brep Sheet(bool upper)
    {
        Point3d[] points = new Point3d[12];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 4; j++)
            {
                var y = (upper ? 1 : 0) + i * .5;
                var z = y == 1 ? (j == 1 ? .5 : j == 2 ? -.5 : 0) : i * (j % 2) * .0625;
                points[i * 4 + j] = new(j, y, z);
            }
        var panel = new BSplineSurface(2, 3, points, [0, 0, 0, 1, 1, 1], upper ? Retimed : Cubic);
        return BrepPrimitives.CreateRectangularSplineSheet(panel, null).WithTolerance(Tolerance);
    }
}
