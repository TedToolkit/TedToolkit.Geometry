// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the corner geometry in solidcore-ops/tests/blend.rs::a_setback_too_long_at_a_corner_is_refused_by_the_kernel.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class PlanarSetbackJunctionTests
{
    /// <summary>Covers inner setback junctions at roundoff scale and preserves the source and edge tolerances.</summary>
    [Test]
    [Arguments(6d, false)]
    [Arguments(9.99, true)]
    public async Task Should_close_the_inner_patch_junctions_of_the_pinned_rectangular_corner(double setback, bool withEdgeZones)
    {
        const double height = 10;
        const double zone = 1e-5;
        var primitive = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, height);
        var input = BrepConverter.ToRecordWithRadialUses(primitive);
        if (withEdgeZones)
            input = input with { Edges = [.. input.Edges.Select(edge => edge with { Tolerance = zone })] };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = JsonSerializer.Serialize(input);
        var stockBefore = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock));
        var corner = new BrepVertexId(Enumerable.Range(0, stock.Vertices.Length).Single(index =>
            stock.GetVertex(new(index)).Point == new Point3d(30, 0, height)));
        var selected = new[] { Pick(stock, new(15, 0, height)), Pick(stock, new(30, 10, height)), Pick(stock, new(30, 0, 5)) };
        var rounds = selected.Select(edge => new BrepEdgeRound(edge, 1)).ToArray();
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var accepted = ExactRoundBuilder.TryInsertPlanarSetback(stock, corner, rounds, setback, out var body);
        await Assert.That(accepted).IsTrue();
        var solid = body ?? throw new InvalidOperationException("Expected the prepared planar corner to close.");
        var full = solid.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((15, 36, 23));
        await Assert.That(solid.Tolerance).IsEqualTo(stock.Tolerance);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(stockBefore);

        var record = BrepConverter.ToRecordWithRadialUses(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var decoded = BrepConverter.ToKernel(record, validateTopology: true);
        var validated = decoded.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validated.IsValid).IsTrue().Because(string.Join(" | ", validated.Findings));
        var volume = decoded.GetVolume(1e-10);
        await Assert.That(volume > 0 && volume < stock.GetVolume(1e-10)).IsTrue();
        var upright = decoded.Faces.ToArray().Single(face => face.SurfaceLabel is CylinderFaceLabel cylinder &&
            cylinder.Radius == 1 && Math.Abs(cylinder.Frame.ZAxis.Z) > 1 - 1e-12);
        var control = upright.Surface.ControlPoints.ToArray();
        await Assert.That(control.Min(point => point.Z)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(control.Max(point => point.Z)).IsEqualTo(height - setback).Within(1e-12);

        var patched = record.Faces.Select((face, index) => (face.SurfaceLabel, index))
            .Where(item => item.SurfaceLabel is SetbackCornerDefinitionRecord).Select(item => item.index).ToHashSet();
        await Assert.That(patched.Count).IsEqualTo(6);
        var oldZones = input.Edges.Select((edge, index) => (edge, index)).Where(item => !selected.Contains(new(item.index)))
            .Select(item => item.edge.Tolerance).ToArray();
        await Assert.That(record.Edges.Take(oldZones.Length).Select(edge => edge.Tolerance).SequenceEqual(oldZones)).IsTrue();
        await Assert.That(record.Edges.Skip(oldZones.Length).All(edge => edge.Tolerance == 0)).IsTrue();

        var grown = record.Vertices.Select((vertex, index) => (vertex, index)).Where(item => item.vertex.Tolerance > 0).ToArray();
        await Assert.That(grown.Length).IsGreaterThan(0);
        foreach (var (vertex, index) in grown)
        {
            await Assert.That(vertex.Tolerance).IsLessThan(1e-12);
            var incident = record.Edges.Where(edge => edge.StartVertex == index || edge.EndVertex == index).ToArray();
            await Assert.That(incident.Length).IsGreaterThan(0);
            await Assert.That(incident.All(edge => edge.Uses is { Length: 2 } uses && uses.All(use => patched.Contains(use.Face)))).IsTrue();
        }
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => new(Enumerable.Range(0, body.Edges.Length).Single(index =>
    {
        var edge = body.GetEdge(new(index));
        return edge.Curve.Evaluate(edge.Interval.Midpoint) == point;
    }));
}
