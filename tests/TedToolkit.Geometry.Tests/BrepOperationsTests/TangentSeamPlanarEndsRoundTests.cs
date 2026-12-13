// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TangentSeamPlanarEndsRoundTests
{
    /// <summary>Extends the two existing end planes when the round reaches the tangent cylinder seams in #3369.</summary>
    [Test]
    public async Task Should_extend_the_existing_end_planes_at_the_tangent_seams()
    {
        const string name = "3369-fillet-edge-ends-on-tangent-seam.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("0DC7BEFC344F9D199111AB861381C236E126117FD24A923F49F5F3334A806CA1");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        var normalized = BrepConverter.ToRecordWithRadialUses(source);
        var snapshot = JsonSerializer.Serialize(stock);

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, [new(new(16), 2)], out var rounded, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        var portable = rounded!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((11, 25, 16));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(9763.665662831354).Within(3e-6);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(3267.7454461759116).Within(1e-3);
        var label = (CylinderFaceLabel)result.GetFace(made[0]).SurfaceLabel!;
        await Assert.That(label.Radius).IsEqualTo(2).Within(1e-12);

        foreach (var (id, x) in new[] { (7, 3.5), (9, 9.5) })
        {
            var cap = result.GetFace(new(id));
            var plane = cap.Plane!;
            var original = source.GetFace(new(id)).Plane!;
            await Assert.That(plane.Origin).IsEqualTo(original.Origin);
            await Assert.That(plane.AxisU).IsEqualTo(original.AxisU);
            await Assert.That(plane.AxisV).IsEqualTo(original.AxisV);
            await Assert.That(result.GetLoop(cap.Loops[0]).TrimCount).IsEqualTo(4);
            foreach (var contact in new Point3d[] { new(x, 2, 9.5), new(x, 0, 7.5) })
                await Assert.That(result.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(contact).Length < 1e-8)).IsEqualTo(1);
        }

        // The tangent lines, semicircles and both sides' authored clocks survive the edit.
        foreach (var i in new[] { 0, 3, 15, 17 })
        {
            await Assert.That(JsonSerializer.Serialize(portable.Edges[i] with { Uses = null }))
                .IsEqualTo(JsonSerializer.Serialize(normalized.Edges[i] with { Uses = null }));
            var edge = new BrepEdgeId(i);
            var oldUses = source.GetRadialEdgeUses(edge).ToArray();
            var keptUses = result.GetRadialEdgeUses(edge).ToArray();
            foreach (var original in oldUses)
            {
                var kept = keptUses.Single(use => use.Face == original.Face);
                var before = source.GetLoop(source.GetFace(original.Face).Loops[original.LoopIndex]).GetTrim(original.TrimIndex);
                var after = result.GetLoop(result.GetFace(kept.Face).Loops[kept.LoopIndex]).GetTrim(kept.TrimIndex);
                var clock = source.GetEdge(edge).Interval;
                await Assert.That(after.IsReversed).IsEqualTo(before.IsReversed);
                foreach (var fraction in new[] { .125, .5, .875 })
                {
                    var parameter = clock.Evaluate(fraction);
                    var uv = before.ParameterCurve.Evaluate(parameter);
                    await Assert.That(after.ParameterCurve.Evaluate(parameter).OffsetFrom(uv).Length).IsLessThan(1e-10);
                }
            }
        }
        foreach (var i in new[] { 18, 19 })
        {
            var edge = new BrepEdgeId(i);
            var original = source.GetEdge(edge);
            var oldClock = original.Interval;
            var kept = result.GetEdge(edge);
            await Assert.That(kept.Interval.IsContainedBy(oldClock) && kept.Interval.Length < oldClock.Length).IsTrue();
            var before = normalized.Edges[i].NativeCarrier!;
            var after = portable.Edges[i].NativeCarrier!;
            await Assert.That(after.Kind).IsEqualTo(before.Kind);
            await Assert.That(after.BareLineBasis).IsEqualTo(before.BareLineBasis);
            await Assert.That(after.FormFingerprint).IsNotEqualTo(before.FormFingerprint);
            var station = kept.Interval.Midpoint;
            await Assert.That(kept.Curve.Evaluate(station).OffsetFrom(original.Curve.Evaluate(station)).Length).IsLessThan(1e-8);
        }
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }
}
