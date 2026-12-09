// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the saved knife profile and the passing SolidCore gallery result 851-fillet-knife-edge-tip-r2.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesKnifeEdgeTests
{
    private const double Tip = 62 + 1d / 6;
    private const double WallRadius = 21;
    private const double Radius = 2;
    private const double ExpectedVolume = 9471.745287300899;

    /// <summary>Closes the knife edge with one circular wall on the analytic contacts, including after rigid placement.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_the_axial_knife_between_the_plane_and_concave_cylinder(bool placed)
    {
        var (source, body, edge, frame) = await ReadStock(placed);
        var original = JsonSerializer.Serialize(source);
        var inputCheck = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(inputCheck.IsValid).IsTrue().Because(string.Join(" | ", inputCheck.Findings));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        var distinct = 2 * Math.Sqrt(WallRadius * Radius);
        var planeX = Tip - distinct;
        var curveX = Tip - distinct * WallRadius / (WallRadius + Radius);
        var curveY = -2 * WallRadius * Radius / (WallRadius + Radius);
        if (!body.TryCreateKnifeEdgeChamferSurface(edge, Radius, out var contacts))
            throw new InvalidOperationException("The previously measured knife edge must supply both contacts.");
        var parameter = double.Lerp(contacts.DomainU.Start, contacts.DomainU.End, .5);
        await Assert.That(frame.ToLocal(contacts.Evaluate(parameter, 0)).OffsetFrom(new(planeX, 0, 5)).Length).IsLessThan(1e-8);
        await Assert.That(frame.ToLocal(contacts.Evaluate(parameter, 1)).OffsetFrom(new(curveX, curveY, 5)).Length).IsLessThan(1e-8);

        if (!BrepOperations.TryRoundSelectedEdges(source, [new(edge, Radius)], out var record, out var added))
            throw new InvalidOperationException("The complete axial knife edge was refused.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(record, validateTopology: true);
        var report = rounded.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(added.Length).IsEqualTo(1);
        if (record.Faces[added[0].Index].SurfaceLabel is not CylinderSurfaceRecord round)
            throw new InvalidOperationException("The added wall must carry its exact rolling cylinder.");
        await Assert.That(round.Radius).IsEqualTo(Radius);
        var center = frame.ToLocal(new Point3d(round.Frame.Origin.X, round.Frame.Origin.Y, round.Frame.Origin.Z));
        await Assert.That(double.Hypot(center.X - planeX, center.Y + Radius)).IsLessThan(1e-8);
        await Assert.That(rounded.GetVolume(1e-9)).IsEqualTo(ExpectedVolume).Within(2e-5);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);

        var kept = source.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Single();
        await Assert.That(record.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Contains(kept)).IsTrue();
        var labels = source.Edges.Select(item => item.CurveLabel).OfType<CircleRecord>().ToHashSet();
        await Assert.That(labels.Count).IsEqualTo(2);
        await Assert.That(labels.SetEquals(record.Edges.Select(item => item.CurveLabel).OfType<CircleRecord>())).IsTrue();
        await CheckRail(rounded, added[0], frame, planeX, 0);
        await CheckRail(rounded, added[0], frame, curveX, curveY);
    }

    /// <summary>Refuses a radius that reaches the end of the original quarter-cylinder support.</summary>
    [Test]
    public async Task Should_refuse_a_knife_round_that_consumes_the_original_wall()
    {
        var (source, _, edge, _) = await ReadStock(placed: false);
        var original = JsonSerializer.Serialize(source);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(source, [new(edge, WallRadius)], out var record, out var made)).IsFalse();
        await Assert.That(record).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Refuses a cap circle whose actual cylindrical trim gap exceeds its narrower stored half-zone.</summary>
    [Test]
    public async Task Should_refuse_a_knife_round_when_a_cylindrical_cap_trim_exceeds_its_half_zone()
    {
        var (stock, _, selected, _) = await ReadStock(placed: false);
        const double zone = 5e-6;
        var source = stock with
        {
            Tolerance = zone,
            Edges = [.. stock.Edges.Select(edge => edge with { Tolerance = zone })],
            Vertices = [.. stock.Vertices.Select(vertex => vertex with { Tolerance = zone })],
        };
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var validity = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(" | ", validity.Findings));
        var rim = new BrepEdgeId(1);
        var edge = body.GetEdge(rim);
        var use = body.GetRadialEdgeUses(rim).ToArray().Single(use => body.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel);
        var face = body.GetFace(use.Face);
        var parameter = edge.Interval.Evaluate(.46875);
        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        var uv = trim.ParameterCurve.Evaluate(parameter);
        var gap = face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(parameter)).Length;
        await Assert.That(gap).IsGreaterThan(zone / 2);
        await Assert.That(gap).IsLessThan(zone);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(source, [new(selected, Radius)], out var record, out var made)).IsFalse();
        await Assert.That(record).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
    }

    private static async Task<(BrepRecord Record, Brep Body, BrepEdgeId Edge, Frame3d Frame)> ReadStock(bool placed)
    {
        const string fixture = "851-fillet-knife-edge-tip-r2.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var archive = new GZipStream(file, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(archive);
        var record = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b22"));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var edge = new BrepEdgeId(4);
        var frame = Frame3d.Identity;
        if (placed)
        {
            if (!Frame3d.TryCreate(new(3, -2, 5), new(0, 1, 0), new(0, 0, 1), out frame))
                throw new InvalidOperationException("The rigid fixture placement is invalid.");
            body = body.Transform(Transform3d.FromFrame(frame));
            record = BrepConverter.ToRecordWithRadialUses(body);
        }
        return (record, body, edge, frame);
    }

    private static async Task CheckRail(Brep body, BrepFaceId round, Frame3d frame, double x, double y)
    {
        var id = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(candidate =>
        {
            var segment = body.GetEdge(candidate);
            var a = frame.ToLocal(segment.Curve.Evaluate(segment.Interval.Min));
            var b = frame.ToLocal(segment.Curve.Evaluate(segment.Interval.Max));
            return double.Hypot(a.X - x, a.Y - y) < 1e-8 && double.Hypot(b.X - x, b.Y - y) < 1e-8 &&
                Math.Abs(Math.Min(a.Z, b.Z)) < 1e-8 && Math.Abs(Math.Max(a.Z, b.Z) - 10) < 1e-8;
        });
        var edge = body.GetEdge(id);
        var uses = body.GetRadialEdgeUses(id).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses.Count(use => use.Face == round)).IsEqualTo(1);
        var material = body.Regions.ToArray().Single(region => !region.IsExterior && !region.IsVoid);
        var sides = body.GetShell(material.Shells[0]).Faces.ToArray().ToDictionary(use => use.Face);
        foreach (var fraction in new[] { .25, .5, .75 })
        {
            var parameter = edge.Interval.Evaluate(fraction);
            if (!body.TryGetEdgeUseFaceFrame(uses[0], parameter, sides[uses[0].Face], out var first) ||
                !body.TryGetEdgeUseFaceFrame(uses[1], parameter, sides[uses[1].Face], out var second))
                throw new InvalidOperationException("The two faces require regular frames on the round contact rail.");
            await Assert.That(first.Normal.Direction.Dot(second.Normal.Direction)).IsEqualTo(1).Within(1e-9);
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var uv = trim.ParameterCurve.Evaluate(parameter);
                await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThan(1e-8);
            }
        }
    }
}
