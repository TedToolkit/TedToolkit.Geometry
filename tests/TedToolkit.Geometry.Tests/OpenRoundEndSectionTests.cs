// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Checks the open-end crease section against an actual selected round and a stationary guide.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class OpenRoundEndSectionTests
{
    [Test]
    public async Task Should_find_only_the_rounds_own_end_curve_at_either_end_of_an_actual_fillet()
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var guide = stock.ClosestEdgeTo(new(0, 0, 15))!.Value.Edge!.Value;
        var origin = stock.GetEdge(guide);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(BrepConverter.ToRecordWithRadialUses(stock),
            [new(guide, .5)], out var result, out var generated)).IsTrue();
        var solid = BrepConverter.ToKernel(result!, validateTopology: true);
        var patch = generated.Single();
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(solid.GetFace(patch).Surface, label: null);
        foreach (var vertex in new[] { origin.StartVertex!.Value, origin.EndVertex!.Value })
        {
            await Assert.That(stock.TryGetOpenRoundEndSection(guide, vertex, out var plane, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            await Assert.That(plane.Origin).IsEqualTo(stock.GetVertex(vertex).Point);
            var direction = stock.GetVertex(origin.EndVertex.Value).Point.OffsetFrom(stock.GetVertex(origin.StartVertex.Value).Point);
            await Assert.That(direction.Dot(plane.Normal)).IsEqualTo(30).Within(1e-10);
            var section = sheet.FindOpenRoundSectionEdge(plane, [new(0), new(0)]);
            await Assert.That(section.HasValue).IsTrue();
            var arc = sheet.GetEdge(section!.Value);
            var middle = arc.Curve.Evaluate(arc.Interval.Midpoint);
            await Assert.That(middle.Z).IsEqualTo(plane.Origin.Z).Within(1e-9);
            await Assert.That(Math.Abs(middle.X - .5) < .5 && Math.Abs(middle.Y - .5) < .5).IsTrue();
            await Assert.That(solid.FindOpenRoundSectionEdge(plane, [patch])).IsNull();
            await Assert.That(sheet.FindOpenRoundSectionEdge(plane, [])).IsNull();
        }
        var coplanar = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3);
        await Assert.That(coplanar.FindOpenRoundSectionEdge(new(default, new(0, 0, 1)), [new(0)])).IsNull();
        await Assert.That(coplanar.FindOpenRoundSectionEdge(new(default, new(1, 0, 0)), [new(0)], 0).HasValue).IsTrue();
    }

    [Test]
    public async Task Should_report_a_stationary_end_even_when_the_curve_leaves_it_in_second_order()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 2);
        var edges = sheet.Edges.ToArray();
        var guide = new BrepEdgeId(0);
        var edge = edges[0];
        var from = sheet.GetVertex(edge.StartVertex!.Value).Point;
        var to = sheet.GetVertex(edge.EndVertex!.Value).Point;
        edges[0] = edge with { Curve = new BSplineCurve(2, [from, from, to], [0, 0, 0, 1, 1, 1]) };
        var target = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
        await Assert.That(target.TryGetOpenRoundEndSection(guide, edge.StartVertex.Value, out _, out var failure)).IsFalse();
        await Assert.That(failure!.Value).IsEqualTo(new BrepMissingEndSection(guide, edge.StartVertex.Value));
        await Assert.That(target.TryGetOpenRoundEndSection(guide, edge.EndVertex.Value, out var plane, out var other)).IsTrue();
        await Assert.That(other).IsNull();
        await Assert.That(plane.Origin).IsEqualTo(to);
        await Assert.That(plane.Normal).IsEqualTo(new Vector3d(1, 0, 0));
    }

    [Test]
    public async Task Should_read_the_native_left_derivative_at_a_trimmed_start_on_an_interior_knot()
    {
        var source = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 2);
        var edges = source.Edges.ToArray();
        var original = edges[0];
        var spline = new BSplineCurve(1, [new(0, -1, 0), new(0, 0, 0), new(3, 0, 0)], [0, 0, .5, 1, 1]);
        edges[0] = original with { Curve = spline, Interval = new(.5, 1) };
        var target = new Brep(source.Vertices.ToArray(), edges, source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray());
        await Assert.That(target.TryGetOpenRoundEndSection(new(0), original.StartVertex!.Value, out var plane, out _)).IsTrue();
        await Assert.That(plane.Normal).IsEqualTo(new Vector3d(0, 1, 0));
    }
}