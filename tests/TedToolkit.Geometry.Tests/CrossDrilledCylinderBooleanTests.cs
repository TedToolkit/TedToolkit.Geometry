// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the unrounded input of fork_eb883ad_keep_features.rs::a_cut_whose_wall_the_round_rolls_on_gets_no_crease.

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class CrossDrilledCylinderBooleanTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Perpendicular_cylinder_difference_opens_both_ends_of_the_drill(bool reversed)
    {
        var stock = BrepPrimitives.CreateCylinder(Frame3d.Identity, 20, 60);
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 5)), 5, 50)
            .Rotate(new(0, 0, 30), new(1, 0, 0), reversed ? -Math.PI / 2 : Math.PI / 2);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var cut = Brep.Boolean(stock, tool, BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo(4);
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward && body.GetMaterialCensus() == (1, 0)).IsTrue();

        // The removed volume integrates the stock's chord length over the drill's circular section.
        const double expected = 72281.370323733499;
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected).Within(expected * 1e-9);
        var wall = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), f => f.SurfaceLabel is CylinderFaceLabel { Radius: 20 }));
        var bore = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), f => f.SurfaceLabel is CylinderFaceLabel { Radius: 5 }));
        var stockLoops = body.GetFace(wall).Loops.ToArray();
        await Assert.That(stockLoops.Length).IsEqualTo(3);
        var signs = new HashSet<int>();
        foreach (var loop in stockLoops.Skip(1))
            foreach (var use in body.GetLoop(loop).Edges.ToArray())
            {
                var adjacent = body.GetRadialEdgeUses(use.Edge).ToArray().Select(r => r.Face).ToHashSet();
                await Assert.That(adjacent.SetEquals([wall, bore])).IsTrue();
                await Assert.That(body.TryBoundEdgeTrimGap(use.Edge, 1e-5, out var gap) && gap <= 1e-5).IsTrue();
                var edge = body.GetEdge(use.Edge);
                foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
                {
                    var p = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                    signs.Add(Math.Sign(p.Y));
                    await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(20d).Within(1e-5);
                    await Assert.That(double.Hypot(p.X, p.Z - 30)).IsEqualTo(5d).Within(1e-5);
                }
            }
        await Assert.That(signs.SetEquals([-1, 1])).IsTrue();
        foreach (var (point, isVoid) in new[] { (new Point3d(0, 0, 30), true), (new Point3d(0, 19, 30), true),
            (new Point3d(0, -19, 30), true), (new Point3d(0, 18, 36), false), (new Point3d(0, 0, 15), false) })
        {
            var region = body.ClassifyPoint(point).Region;
            await Assert.That(region.HasValue && body.GetRegion(region.Value).IsVoid == isVoid).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(before);
    }

    [Test]
    public async Task Tracked_difference_keeps_the_stock_caps_and_the_trimmed_drill_wall()
    {
        var stock = BrepPrimitives.CreateCylinder(Frame3d.Identity, 20, 60);
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 5)), 5, 50)
            .Rotate(new(0, 0, 30), new(1, 0, 0), Math.PI / 2);
        var first = Tag(stock, false);
        var second = Tag(tool, true);
        var cut = BrepProvenance.Boolean(first, second, BrepBooleanOperation.Difference);
        await Assert.That(cut.Body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var namedStockEdges = new HashSet<BrepEdgeId>();
        var namedStockVertices = new List<int>();
        var boreSeams = new List<int>();
        for (var i = 0; i < cut.Body.Faces.Length; ++i)
        {
            var id = new BrepFaceId(i);
            var face = cut.Body.GetFace(id);
            var fromTool = face.SurfaceLabel is CylinderFaceLabel { Radius: 5 };
            var source = fromTool ? tool : stock;
            var original = Array.FindIndex(source.Faces.ToArray(), f => ReferenceEquals(f.Surface, face.Surface));
            await Assert.That(original).IsGreaterThanOrEqualTo(0);
            await Assert.That(cut.GetFace<Origin>(id)).IsEqualTo(new Origin(fromTool, original));
        }
        for (var i = 0; i < cut.Body.Edges.Length; ++i)
        {
            var id = new BrepEdgeId(i);
            var value = cut.GetEdge<Origin>(id);
            if (value is null) continue;
            var e = cut.Body.GetEdge(id);
            if (value.Tool)
            {
                var seam = tool.GetEdge(new(value.Index));
                var ends = new[] { seam.Curve.Evaluate(seam.Interval.Min), seam.Curve.Evaluate(seam.Interval.Max) };
                await Assert.That(ends.All(p => Math.Abs(p.X - 5) < 1e-8 && Math.Abs(p.Z - 30) < 1e-8)).IsTrue();
                await Assert.That(Math.Abs(e.Curve.Evaluate(e.Interval.Midpoint).X - 5)).IsLessThan(1e-8);
                boreSeams.Add(value.Index);
            }
            else
            {
                var original = new BrepEdgeId(value.Index);
                await Assert.That(e.Curve.Evaluate(e.Interval.Midpoint)).IsEqualTo(stock.GetEdge(original).Curve.Evaluate(stock.GetEdge(original).Interval.Midpoint));
                namedStockEdges.Add(original);
            }
        }
        await Assert.That(namedStockEdges.Count).IsEqualTo(3);
        await Assert.That(boreSeams.Count).IsEqualTo(1);
        for (var i = 0; i < cut.Body.Vertices.Length; ++i)
        {
            var id = new BrepVertexId(i);
            if (cut.GetVertex<Origin>(id) is not { } value) continue;
            await Assert.That(value.Tool).IsFalse();
            await Assert.That(cut.Body.GetVertex(id).Point).IsEqualTo(stock.GetVertex(new(value.Index)).Point);
            namedStockVertices.Add(value.Index);
        }
        await Assert.That(namedStockVertices.Order().ToArray()).IsEquivalentTo(new[] { 0, 1 });

        static BrepProvenance Tag(Brep body, bool tool)
        {
            var tag = new BrepProvenance(body);
            for (var i = 0; i < body.Faces.Length; ++i) tag = tag.WithFace(new(i), new Origin(tool, i));
            for (var i = 0; i < body.Edges.Length; ++i) tag = tag.WithEdge(new(i), new Origin(tool, i));
            for (var i = 0; i < body.Vertices.Length; ++i) tag = tag.WithVertex(new(i), new Origin(tool, i));
            return tag;
        }
    }

    private sealed record Origin(bool Tool, int Index) : IBrepProvenance<Origin>
    {
        public static ulong Id => 87_841;
        public Origin Split(Origin? child) => this;
        public Origin Merge(Origin? survivor) => survivor ?? this;
        public Origin Coincident(Origin? survivor) => survivor ?? this;
    }
}
