// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p8.rs::a_vertex_loop_point_beside_an_arc_goes_to_the_loop_it_lies_in
// and the paired rectangles in a_vertex_loop_point_goes_to_the_piece_it_lies_on.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CreasedSurfaceLoopGroupTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_put_the_vertex_on_the_face_containing_its_dropped_uv(bool creaseU, bool creaseV)
    {
        var surface = CreasedSurfaceVertexLoopTests.CreateSupport(creaseU, creaseV);
        var low = Box(.1, .1, .4, .4);
        var high = Box(.1, .6, .4, .9);
        var a = surface.Evaluate(.25, .25);
        var b = surface.Evaluate(.25, .75);
        var sheet = BrepPrimitives.CreateUvTrimmedSurfaceSheets(surface, [low, high], [a, b]);
        await CheckGroups(sheet, 2);
        await CheckHolder(sheet, a, surface.Evaluate(.1, .1));
        await CheckHolder(sheet, b, surface.Evaluate(.1, .6));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_the_outer_curve_for_all_eleven_sites_just_inside_the_arc(bool bitten)
    {
        var surface = CreasedSurfaceVertexLoopTests.CreateSupport(true, false);
        var center = new Point2d(.25, bitten ? .3 : .75);
        var radius = bitten ? .0998 : .1;
        var first = bitten ? CutBox(center) : Box(.1, .1, .4, .4);
        var second = bitten ? HalfDisk(center, radius) : Circle(center, radius);
        var sites = new Point3d[11];
        for (var i = 1; i <= sites.Length; i++)
        {
            var angle = -i * Math.PI / 24;
            sites[i - 1] = surface.Evaluate(center.X + (radius - .0003) * Math.Cos(angle),
                center.Y + (radius - .0003) * Math.Sin(angle));
        }
        var record = BrepOperations.CreateUvTrimmedSurfaceSheets((SplineSurfaceRecord)SurfaceConverter.ToRecord(surface),
            [first.Select(UvCurveConverter.ToRecord).ToImmutableArray(), second.Select(UvCurveConverter.ToRecord).ToImmutableArray()],
            sites.Select(point => new Coordinate3(point.X, point.Y, point.Z)).ToArray());
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(record, validateTopology: true);
        await CheckGroups(sheet, sites.Length);
        var corner = surface.Evaluate(center.X + radius, center.Y);
        foreach (var point in sites)
            await CheckHolder(sheet, point, corner);
    }

    [Test]
    public async Task Should_refuse_intersecting_outer_loops_and_a_point_on_an_empty_piece()
    {
        var support = CreasedSurfaceVertexLoopTests.CreateSupport(true, false);
        var low = Box(.1, .1, .4, .4);
        var high = Box(.1, .6, .4, .9);
        var overlap = Box(.2, .2, .45, .45);
        await Assert.That(() => BrepPrimitives.CreateUvTrimmedSurfaceSheets(support, [low, overlap]))
            .Throws<ArgumentException>();
        var unoccupied = support.Evaluate(.75, .75);
        await Assert.That(() => BrepPrimitives.CreateUvTrimmedSurfaceSheets(support, [low, high], [unoccupied]))
            .Throws<ArgumentException>().WithMessageMatching("*lies on no piece of the creased surface that bounds a face*");
    }

    private static async Task CheckGroups(Brep sheet, int count)
    {
        await Assert.That(sheet.Faces.Length).IsEqualTo(2);
        await Assert.That(sheet.Loops.ToArray().Count(loop => loop.Vertex.HasValue)).IsEqualTo(count);
        var validity = sheet.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));
    }

    private static async Task CheckHolder(Brep sheet, Point3d point, Point3d corner)
    {
        var owner = Enumerable.Range(0, sheet.Faces.Length).Single(i =>
            sheet.GetFace(new(i)).Loops.ToArray().Any(id =>
                sheet.GetLoop(id).Vertex is { } vertex && sheet.GetVertex(vertex).Point == point));
        var distance = sheet.GetFaceEdgeIds(new(owner)).Select(id => sheet.GetEdge(id).StartVertex!.Value)
            .Min(id => sheet.GetVertex(id).Point.OffsetFrom(corner).Length);
        await Assert.That(distance).IsLessThanOrEqualTo(1e-9);
    }

    private static ImmutableArray<ICurve2d> Box(double x0, double y0, double x1, double y1) =>
    [
        Line(x0, y0, x1, y0), Line(x1, y0, x1, y1),
        Line(x1, y1, x0, y1), Line(x0, y1, x0, y0),
    ];

    private static ImmutableArray<ICurve2d> Circle(Point2d center, double radius) =>
    [
        Arc(center, radius, 0, 90), Arc(center, radius, 90, 180),
        Arc(center, radius, 180, 270), Arc(center, radius, 270, 360),
    ];

    private static ImmutableArray<ICurve2d> CutBox(Point2d center) =>
    [
        Line(.1, .1, .4, .1), Line(.4, .1, .4, .3), Line(.4, .3, .35, .3),
        Arc(center, .1, 360, 270), Arc(center, .1, 270, 180),
        Line(.15, .3, .1, .3), Line(.1, .3, .1, .1),
    ];

    private static ImmutableArray<ICurve2d> HalfDisk(Point2d center, double radius) =>
    [
        Arc(center, radius, 180, 225), Arc(center, radius, 225, 270),
        Arc(center, radius, 270, 315), Arc(center, radius, 315, 360),
        Line(.25 + radius, .3, .3, .3), Line(.3, .3, .2, .3), Line(.2, .3, .25 - radius, .3),
    ];

    private static BSplineCurve2d Line(double x0, double y0, double x1, double y1) =>
        new(1, [new(x0, y0), new(x1, y1)], [0, 0, 1, 1]);

    private static HomogeneousBSplineCurve2d Arc(Point2d center, double radius, double start, double end)
    {
        var weight = Math.Cos((end - start) * Math.PI / 360);
        return new(2, [Control(start, 1), Control((start + end) / 2, weight), Control(end, 1)], [0, 0, 0, 1, 1, 1]);

        HomogeneousPoint2d Control(double degrees, double w)
        {
            var angle = degrees * Math.PI / 180;
            return new(new(center.X * w + radius * Math.Cos(angle), center.Y * w + radius * Math.Sin(angle)), w);
        }
    }
}
