// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CreateNonManifoldLinearSweepOntoEdgeTests
{
    private static readonly Vector3d Z = new(0, 0, 1);

    /// <summary>Replays the pinned twelve-edge box matrix along positive Z.</summary>
    [Test]
    public async Task Should_build_the_pinned_four_top_fins_and_refuse_the_other_eight_edges() =>
        await CheckSignedBoxEdges(5, finHeight: 10);

    /// <summary>Checks that the sign of travel exchanges the two horizontal sets of accepted edges.</summary>
    [Test]
    public async Task Should_build_the_four_bottom_fins_for_negative_travel() =>
        await CheckSignedBoxEdges(-5, finHeight: 0);

    /// <summary>Checks the inclusive edge cutoff and the next representable outward displacement.</summary>
    [Test]
    public async Task Should_refuse_a_planar_edge_at_the_source_tolerance_and_admit_the_next_distance()
    {
        const double clearance = .25;
        var source = Box().WithTolerance(clearance);
        var id = ReadEdge(source, new(5, 0, 10));
        var selection = new BrepSweepSelection(source, edges: [id]);
        await Assert.That(() => BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, Z, clearance, BrepSweepJoin.Separate))
            .Throws<ArgumentException>().WithMessageMatching($"*Selected planar edge {id.Index}*source tolerance 0.25*");
        var advanced = BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, Z, Math.BitIncrement(clearance), BrepSweepJoin.Separate);
        await Assert.That(advanced.Faces.Length).IsEqualTo(7);
        await Assert.That(advanced.GetFaceArea(new(6), 1e-8)).IsEqualTo(2.5d).Within(1e-6);
    }

    /// <summary>Checks that the native outward diagonal needs only one positive support component.</summary>
    [Test]
    public async Task Should_build_the_outward_diagonal_fin_and_refuse_its_inward_mirror()
    {
        var source = Box();
        var id = ReadEdge(source, new(5, 0, 0));
        await AssertAttachedExteriorFin(source, id, new(0, -1, 1), 5);
        await AssertRefused(source, id, new(0, 1, 1), 5);
    }

    /// <summary>Leaves an edge with one exterior sheet face on the ordinary sweep path.</summary>
    [Test]
    public async Task Should_keep_the_one_face_sheet_fallback()
    {
        var source = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 10, 10);
        await AssertAttachedExteriorFin(source, ReadEdge(source, new(5, 0, 0)), Z, 5);
    }

    private static async Task CheckSignedBoxEdges(double distance, double finHeight)
    {
        var source = Box();
        var snapshot = Snapshot(source);
        await Assert.That(source.Edges.Length).IsEqualTo(12);
        var fins = 0;
        var refusals = 0;
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (Midpoint(source, id).Z == finHeight)
            {
                await AssertAttachedExteriorFin(source, id, Z, distance);
                fins++;
            }
            else
            {
                await AssertRefused(source, id, Z, distance);
                refusals++;
            }
        }
        await Assert.That((fins, refusals)).IsEqualTo((4, 8));
        await Assert.That(Snapshot(source)).IsEqualTo(snapshot);
    }

    private static async Task AssertRefused(Brep source, BrepEdgeId id, Vector3d direction, double distance)
    {
        var selection = new BrepSweepSelection(source, edges: [id]);
        await Assert.That(() => BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, direction, distance))
            .Throws<ArgumentException>().WithMessageMatching($"*Selected planar edge {id.Index} sweeps onto its body*");
    }

    private static async Task AssertAttachedExteriorFin(Brep source, BrepEdgeId id, Vector3d direction, double distance)
    {
        var selection = new BrepSweepSelection(source, edges: [id]);
        var result = BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, direction, distance);
        var added = new BrepFaceId(source.Faces.Length);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length))
            .IsEqualTo((source.Faces.Length + 1, source.Edges.Length + 3, source.Vertices.Length + 2));
        await Assert.That(result.GetFaceArea(added, 1e-8)).IsEqualTo(50d).Within(1e-6);
        var edge = source.GetEdge(id);
        var a = edge.Curve.Evaluate(edge.Interval.Min);
        var b = edge.Curve.Evaluate(edge.Interval.Max);
        var step = direction.Divide(direction.Length).Scale(distance);
        var expected = Bounds3d.Empty.Include(a).Include(b).Include(a.Along(step, 1)).Include(b.Along(step, 1));
        var bound = result.GetFaceBounds(added, BrepBoundsMode.Tight, 1e-8);
        await Assert.That(bound.Min.OffsetFrom(expected.Min).Length).IsLessThan(1e-6);
        await Assert.That(bound.Max.OffsetFrom(expected.Max).Length).IsLessThan(1e-6);
        await Assert.That(result.GetRadialEdgeUses(id).ToArray().Any(use => use.Face == added)).IsTrue();
        await Assert.That(result.Shells.ToArray().Any(shell => result.GetRegion(shell.Region).IsExterior &&
            shell.Faces.Contains(new BrepFaceUse(added, false)) && shell.Faces.Contains(new BrepFaceUse(added, true)))).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo(source.GetMaterialCensus());
    }

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);

    private static BrepEdgeId ReadEdge(Brep body, Point3d midpoint) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => Midpoint(body, id) == midpoint);

    private static Point3d Midpoint(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        return edge.Curve.Evaluate(edge.Interval.Midpoint);
    }

    private static string Snapshot(Brep body) => JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
}
