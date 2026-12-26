// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface_extend.rs::two_strips_extended_at_each_other_meet_on_their_planes_line,
// two_strips_of_one_height_meet_top_to_top and extending_at_each_other_refused.

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetCornerExtensionParityTests
{
    private static readonly Point3d Corner = new(20, 20, 0);

    [Test]
    [Arguments(CertifiedSurfaceContinuation.Natural, false)]
    [Arguments(CertifiedSurfaceContinuation.Natural, true)]
    [Arguments(CertifiedSurfaceContinuation.Tangent, false)]
    [Arguments(CertifiedSurfaceContinuation.Curvature, false)]
    public async Task Should_join_the_shorter_strip_to_a_split_side_of_the_other(CertifiedSurfaceContinuation mode, bool swapped)
    {
        var source = FoldedPlate(30, 5, 15, 8);
        var (a, b) = Pick(source);
        var result = source.ExtendSheetCorner(swapped ? [b, a] : [a, b], mode);
        var alpha = Math.PI / 6;
        var beta = Math.PI / 12;
        var extraA = 25 * Math.Sin(alpha) / (2 * Math.Tan(beta));
        var extraB = 64 * Math.Sin(beta) / (2 * Math.Tan(alpha));
        await Assert.That(result.GetFaceArea(new(0))).IsEqualTo(400d).Within(1e-6);
        await Assert.That(result.GetFaceArea(new(1))).IsEqualTo(100 + extraA).Within(1e-7);
        await Assert.That(result.GetFaceArea(new(2))).IsEqualTo(160 + extraB).Within(1e-7);
        var p = new Point3d(20 + 8 * Math.Sin(beta) / Math.Tan(alpha), 20 + 8 * Math.Cos(beta), 8 * Math.Sin(beta));
        var q = new Point3d(20 + 5 * Math.Cos(alpha), 20 + 2.5 / Math.Tan(beta), 2.5);
        await AssertJoint(result, p);
        await Assert.That(result.Edges.Length).IsEqualTo(source.Edges.Length);
        await Assert.That(result.Vertices.Length).IsEqualTo(source.Vertices.Length);
        await Assert.That(result.Vertices.ToArray().Any(v => Near(v.Point, q))).IsTrue();
        var free = Find(result, new((p.X + q.X) / 2, (p.Y + q.Y) / 2, (p.Z + q.Z) / 2));
        await Assert.That(result.IsLaminaEdge(free)).IsTrue();
        await Assert.That(source.GetFaceArea(new(1))).IsEqualTo(100d).Within(1e-7);
    }

    [Test]
    public async Task Should_end_an_equal_height_joint_on_both_tops()
    {
        var source = FoldedPlate(30, 5, 30, 5);
        var (a, b) = Pick(source);
        var result = source.ExtendSheetCorner([a, b]);
        var x = 20 + 5 * Math.Cos(Math.PI / 6);
        await AssertJoint(result, new(x, x, 2.5));
        await Assert.That(result.Edges.Length).IsEqualTo(source.Edges.Length - 1);
        await Assert.That(result.Vertices.Length).IsEqualTo(source.Vertices.Length - 1);
        await Assert.That(Area(result)).IsEqualTo(600 + 25 * Math.Cos(Math.PI / 6)).Within(1e-6);
    }

    [Test]
    public async Task Should_refuse_bad_picks_and_sides_that_meet_only_behind_their_ends()
    {
        var sheet = FoldedPlate(30, 5, 15, 8);
        var (a, b) = Pick(sheet);
        var opposite = Find(sheet, new(20 + 2.5 * Math.Cos(Math.PI / 6), 0, 1.25));
        var across = Find(sheet, new(0, 20 + 4 * Math.Cos(Math.PI / 12), 4 * Math.Sin(Math.PI / 12)));
        var side = Find(sheet, new(20, 10, 0));
        await Assert.That(() => sheet.ExtendSheetCorner([a])).Throws<ArgumentException>();
        await Assert.That(() => sheet.ExtendSheetCorner([a, opposite])).Throws<ArgumentException>();
        await Assert.That(() => sheet.ExtendSheetCorner([opposite, across])).Throws<ArgumentException>();
        await Assert.That(() => sheet.ExtendSheetCorner([side, b])).Throws<ArgumentException>();
        await Assert.That(() => sheet.ExtendSheetCorner([a, b], CertifiedSurfaceContinuation.Ruled))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.ExtendSheetCorner([a, b], cancellationToken: new(true))).Throws<OperationCanceledException>();
        foreach (var (first, second) in new[] { (30d, -30d), (0d, 15d), (30d, 0d), (90d, 90d), (1d, 89d) })
        {
            var refusal = FoldedPlate(first, 5, second, 8);
            var (x, y) = Pick(refusal);
            await Assert.That(() => refusal.ExtendSheetCorner([x, y])).Throws<NotSupportedException>();
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_quarter_circle_cut_out_of_the_plate_when_the_two_strips_meet(bool swapped)
    {
        // surface_extend.rs::bitten_plate removes the quarter disk opposite the selected corner.
        var bite = new CircularArc3d(new(Frame3d.Identity, 5), 0, Math.PI / 2).ToBSplineCurve().Reverse();
        var floor = BrepPrimitives.CreatePlanarFaces([
            new LineSegment3d(new(5, 0, 0), new(20, 0, 0)),
            new LineSegment3d(new(20, 0, 0), Corner),
            new LineSegment3d(Corner, new(0, 20, 0)),
            new LineSegment3d(new(0, 20, 0), new(0, 5, 0)), bite]);
        var source = FoldedPlate(30, 5, 15, 8, floor);
        var middle = 5 / Math.Sqrt(2);
        var arc = Find(source, new(middle, middle, 0));
        source = source.WithFaceMassAttribute(new(0), new(2, .5)).WithEdgeMassAttribute(arc, new(3, .2));
        var before = source.GetEdge(arc);
        var baseArea = 400 - 6.25 * Math.PI;
        await Assert.That(source.Faces.Length).IsEqualTo(3);
        await Assert.That(source.Edges.Length).IsEqualTo(11);
        await Assert.That(source.Vertices.Length).IsEqualTo(9);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(source.GetFaceArea(new(0))).IsEqualTo(baseArea).Within(1e-6);

        var (a, b) = Pick(source);
        var result = source.ExtendSheetCorner(swapped ? [b, a] : [a, b]);
        var alpha = Math.PI / 6;
        var beta = Math.PI / 12;
        var rise = 8 * Math.Sin(beta);
        await AssertJoint(result, new(20 + rise / Math.Tan(alpha), 20 + 8 * Math.Cos(beta), rise));
        await Assert.That(result.Edges.Length).IsEqualTo(11);
        await Assert.That(result.Vertices.Length).IsEqualTo(9);
        await Assert.That(result.GetFaceArea(new(0))).IsEqualTo(baseArea).Within(1e-6);
        await Assert.That(result.GetFaceArea(new(1))).IsEqualTo(100 + 25 * Math.Sin(alpha) / (2 * Math.Tan(beta))).Within(1e-7);
        await Assert.That(result.GetFaceArea(new(2))).IsEqualTo(160 + 64 * Math.Sin(beta) / (2 * Math.Tan(alpha))).Within(1e-7);
        var kept = result.GetFace(new(0));
        await Assert.That(kept.MassAttribute).IsEqualTo(source.GetFace(new(0)).MassAttribute);
        await Assert.That(kept.Surface.ActiveSurfaceBounds).IsEqualTo(source.GetFace(new(0)).Surface.ActiveSurfaceBounds);
        var id = Find(result, new(middle, middle, 0));
        var after = result.GetEdge(id);
        await Assert.That(result.IsLaminaEdge(id)).IsTrue();
        await Assert.That(after.MassAttribute).IsEqualTo(before.MassAttribute);
        await Assert.That(after.Interval).IsEqualTo(before.Interval);
        if (after.Curve is not BSplineCurve spline || !spline.TryGetAnalyticGeometry(out var geometry, after.Interval) ||
            geometry is not CircularArc3d arcForm)
            throw new InvalidOperationException("The retained trim lost its quarter circle.");
        await Assert.That(arcForm.Circle.Radius).IsEqualTo(5d).Within(1e-9);
        await Assert.That(Near(arcForm.Circle.Center, default)).IsTrue();
        await Assert.That(arcForm.EndAngleRadians - arcForm.StartAngleRadians).IsEqualTo(Math.PI / 2).Within(1e-9);
        await Assert.That(source.GetFaceArea(new(1))).IsEqualTo(100d).Within(1e-7);
    }

    private static async Task AssertJoint(Brep result, Point3d end)
    {
        await Assert.That(result.Faces.Length).IsEqualTo(3);
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(result.IsOrientedSheet).IsTrue();
        var id = result.GetFaceEdgeIds(new(1)).Intersect(result.GetFaceEdgeIds(new(2))).Single();
        await Assert.That(result.GetRadialEdgeUses(id).Length).IsEqualTo(2);
        var edge = result.GetEdge(id);
        var low = edge.Curve.Evaluate(edge.Interval.Min);
        var high = edge.Curve.Evaluate(edge.Interval.Max);
        await Assert.That(Near(low, Corner) && Near(high, end) || Near(low, end) && Near(high, Corner)).IsTrue();
    }

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length < 1e-9;

    private static double Area(Brep sheet) => Enumerable.Range(0, sheet.Faces.Length).Sum(i => sheet.GetFaceArea(new(i)));

    private static Brep FoldedPlate(double angleX, double widthX, double angleY, double widthY, Brep? floor = null)
    {
        var x = angleX * Math.PI / 180;
        var y = angleY * Math.PI / 180;
        floor ??= BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new(0, 0, 20, 20));
        var first = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(20, 0, 0),
            new(Math.Cos(x), 0, Math.Sin(x)), new(0, 1, 0)), new(0, 0, widthX, 20));
        var second = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 20, 0),
            new(1, 0, 0), new(0, Math.Cos(y), Math.Sin(y))), new(0, 0, 20, widthY));
        return BrepStitcher.StitchAdvanced([floor, first, second], Brep.DefaultTolerance,
            new(SplitEdgesAtVertices: false)).Body;
    }

    private static (BrepEdgeId A, BrepEdgeId B) Pick(Brep sheet)
    {
        BrepEdgeId End(int panel) => sheet.GetFaceEdgeIds(new(panel)).Single(e =>
            sheet.IsLaminaEdge(e) && (Near(sheet.GetVertex(sheet.GetEdge(e).StartVertex!.Value).Point, Corner) ||
                                     Near(sheet.GetVertex(sheet.GetEdge(e).EndVertex!.Value).Point, Corner)));
        return (End(1), End(2));
    }

    private static BrepEdgeId Find(Brep sheet, Point3d at) => Enumerable.Range(0, sheet.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => sheet.ClosestPointOnEdge(id, at) is { Distance: < 1e-8 });
}
