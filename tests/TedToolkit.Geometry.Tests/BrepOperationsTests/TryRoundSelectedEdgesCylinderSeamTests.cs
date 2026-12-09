// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the saved stock and measured result in SolidCore gallery case #15934.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesCylinderSeamTests
{
    private const double Height = 11;
    private const double Radius = 2.5;
    private const double ExpectedVolume = 2174.9487691052423;
    private const double SeamAngle = .6131;

    /// <summary>Moves the cylindrical contact past the full source seam and closes the new round on both existing supports.</summary>
    [Test]
    public async Task Should_round_the_axial_edge_across_the_same_cylinder_seam()
    {
        var source = await ReadStock();
        var original = JsonSerializer.Serialize(source);
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var before = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(before.IsValid).IsTrue().Because(string.Join(" | ", before.Findings));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(2138.97517481904).Within(1e-6);
        var selected = FindRails(body, 3, 4).Single();
        var (sin, cos) = Math.SinCos(SeamAngle);
        var seam = FindRails(body, 5 * cos, 5 * sin).Single();
        var oldSupports = body.GetRadialEdgeUses(seam).ToArray();
        await Assert.That(oldSupports.Length).IsEqualTo(2);
        await Assert.That(oldSupports.All(use => body.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel)).IsTrue();

        if (!BrepOperations.TryRoundSelectedEdges(source, [new(selected, Radius)], out var edited, out var added))
            throw new InvalidOperationException("The round should cross the entire cylinder seam.");
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(edited, validateTopology: true);
        var resultCheck = rounded.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(resultCheck.IsValid).IsTrue().Because(string.Join(" | ", resultCheck.Findings));
        await Assert.That(rounded.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((9, 21, 14));
        await Assert.That(rounded.GetVolume(1e-9)).IsEqualTo(ExpectedVolume).Within(1e-6);
        await Assert.That(FindRails(rounded, 5 * cos, 5 * sin).Length).IsEqualTo(0);
        await Assert.That(FindRails(rounded, 3, 4).Length).IsEqualTo(0);
        await Assert.That(added.Length).IsEqualTo(1);
        var round = added.Single();
        var x = Math.Sqrt(54);
        var roundSurface = rounded.GetFace(round).Surface;
        var roundSupport = new CylinderSurface3d(Frame3d.Identity.Translate(new(x, 1.5, 0)), Radius);
        await Assert.That(roundSurface.IsWithinStripSupport(roundSurface.ActiveSurfaceBounds, roundSupport, 0, 1e-8,
            CancellationToken.None)).IsTrue();

        await CheckRail(rounded, round, x, 4, onPlane: true);
        await CheckRail(rounded, round, x * 2 / 3, 1, onPlane: false);
        foreach (var (px, py) in new[] { (-3d, 4d), (-10d, 10d), (10d, 10d) })
        {
            var retainedBefore = body.GetEdge(FindRails(body, px, py).Single());
            var retainedAfter = rounded.GetEdge(FindRails(rounded, px, py).Single());
            await Assert.That(retainedAfter.Interval).IsEqualTo(retainedBefore.Interval);
            await Assert.That(retainedAfter.Tolerance).IsEqualTo(retainedBefore.Tolerance);
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Refuses a radius outside the planar support and refuses selecting the already smooth cylinder seam.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_oversize_round_or_the_smooth_seam_atomically(bool smoothSeam)
    {
        var source = await ReadStock();
        var original = JsonSerializer.Serialize(source);
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var (sin, cos) = Math.SinCos(SeamAngle);
        var edge = smoothSeam ? FindRails(body, 5 * cos, 5 * sin).Single() : FindRails(body, 3, 4).Single();
        var radius = smoothSeam ? Radius : 10;
        await Assert.That(BrepOperations.TryRoundSelectedEdges(source, [new(edge, radius)], out var edited, out var added)).IsFalse();
        await Assert.That(edited).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    private static async Task<BrepRecord> ReadStock()
    {
        const string fixture = "15934-round-cylinder-wall-edge-across-the-cylinders-split.bodies.json.gz";
        using var stream = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var archive = new GZipStream(stream, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(archive);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b8"));
    }

    private static BrepEdgeId[] FindRails(Brep body, double x, double y) => [.. Enumerable.Range(0, body.Edges.Length)
        .Select(index => new BrepEdgeId(index)).Where(id =>
        {
            var edge = body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            return double.Hypot(a.X - x, a.Y - y) < 1e-8 && double.Hypot(b.X - x, b.Y - y) < 1e-8 &&
                Math.Abs(Math.Min(a.Z, b.Z)) < 1e-8 && Math.Abs(Math.Max(a.Z, b.Z) - Height) < 1e-8;
        })];

    private static async Task CheckRail(Brep body, BrepFaceId round, double x, double y, bool onPlane)
    {
        var id = FindRails(body, x, y).Single();
        var edge = body.GetEdge(id);
        var uses = body.GetRadialEdgeUses(id).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        var mate = body.GetFace(uses.Single(use => use.Face != round).Face);
        if (onPlane)
            await Assert.That(mate.Plane is not null).IsTrue();
        else
            await Assert.That(mate.SurfaceLabel is CylinderFaceLabel cylinder && Math.Abs(cylinder.Radius - 5) < 1e-8).IsTrue();

        var region = body.Regions.ToArray().Single(item => !item.IsVoid && !item.IsExterior);
        var sides = body.GetShell(region.Shells[0]).Faces.ToArray().ToDictionary(use => use.Face);
        foreach (var station in new[] { .25, .5, .75 })
        {
            var parameter = edge.Interval.Evaluate(station);
            if (!body.TryGetEdgeUseFaceFrame(uses[0], parameter, sides[uses[0].Face], out var first) ||
                !body.TryGetEdgeUseFaceFrame(uses[1], parameter, sides[uses[1].Face], out var second))
                throw new InvalidOperationException("The new contact requires regular face frames on both radial uses.");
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
