// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConsumedDiscWallRoundTests
{
    /// <summary>Rounds both #854 cylinder rims to the shared equator and retains the two authored cap charts.</summary>
    [Test]
    public async Task Should_meet_both_rounds_at_the_exact_equator()
    {
        const string name = "854-fillet-revolved-disc-both-rims-full-round.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("AE948DD004161C7BDE66A134722A14027B2DE27D61C2C0BDC1EF398A6B647EB6");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(Math.PI * 225 * 5).Within(1e-7);
        var lower = source.GetFace(new(2));
        await Assert.That(Math.Abs(lower.Plane!.AxisU.Z) is > 0 and < 1e-15).IsTrue();
        var originalRim = (HomogeneousBSplineCurve)source.GetEdge(new(1)).Curve;
        var originalTrim = (HomogeneousBSplineCurve2d)source.GetLoop(lower.Loops[0]).GetTrim(0).ParameterCurve;
        await Assert.That(Math.Abs(originalTrim.Knots[3] - originalRim.Knots[3]) is > 0 and < 1e-12).IsTrue();
        var snapshot = JsonSerializer.Serialize(stock);

        BrepEdgeRound[] picks = [new(new(2), 2.5), new(new(1), 2.5)];
        foreach (var input in new[] { picks, Enumerable.Reverse(picks).ToArray() })
        {
            var accepted = BrepOperations.TryRoundSelectedEdges(stock, input, out var rounded, out var made);
            await Assert.That(accepted).IsTrue();
            await Assert.That(made.Length).IsEqualTo(2);
            var portable = rounded!;
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var result = BrepConverter.ToKernel(portable, validateTopology: true);
            await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((4, 5, 3));

            const double major = 12.5;
            const double round = 2.5;
            var volume = result.GetVolume(1e-8);
            var area = result.GetSurfaceArea(1e-8);
            await Assert.That(volume).IsEqualTo(3290.881951426291).Within(3e-6);
            await Assert.That(area).IsEqualTo(1677.1377956571994).Within(3e-6);
            var sectionMoment = 2 * round * major * major + Math.PI * major * round * round + 4d / 3 * round * round * round;
            await Assert.That(volume).IsEqualTo(Math.PI * sectionMoment).Within(3e-6);
            await Assert.That(area).IsEqualTo(2 * Math.PI * (major * major + round * (Math.PI * major + 2 * round))).Within(3e-6);

            foreach (var id in made)
            {
                var label = (TorusFaceLabel)result.GetFace(id).SurfaceLabel!;
                await Assert.That(label.MajorRadius).IsEqualTo(major);
                await Assert.That(label.MinorRadius).IsEqualTo(round);
                await Assert.That(label.Frame.Origin).IsEqualTo(new Point3d(0, 0, -2.5));
            }
            foreach (var i in new[] { 1, 2 })
            {
                var id = new BrepFaceId(i);
                var original = source.GetFace(id);
                var cap = result.GetFace(id);
                var originalPlane = original.Plane!;
                var plane = cap.Plane!;
                await Assert.That(plane.Origin).IsEqualTo(originalPlane.Origin);
                await Assert.That(plane.AxisU).IsEqualTo(originalPlane.AxisU);
                await Assert.That(plane.AxisV).IsEqualTo(originalPlane.AxisV);
                await Assert.That(cap.Surface.ActiveSurfaceBounds).IsEqualTo(original.Surface.ActiveSurfaceBounds);
                var rim = new BrepEdgeId(i);
                await Assert.That(result.GetEdge(rim).Interval).IsEqualTo(source.GetEdge(rim).Interval);
                await Assert.That(((Circle3d)result.GetEdge(rim).CurveLabel!).Radius).IsEqualTo(major);
            }

            var equator = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).Single(edge =>
                result.GetRadialEdgeUses(edge) is [var a, var b] && a.Face != b.Face && made.Contains(a.Face) && made.Contains(b.Face));
            var shared = result.GetEdge(equator);
            await Assert.That(shared.StartVertex).IsEqualTo(shared.EndVertex);
            await Assert.That(shared.Interval).IsEqualTo(source.GetEdge(new(1)).Interval);
            var uses = result.GetRadialEdgeUses(equator).ToArray();
            var material = result.Shells.ToArray().Single(shell => !result.GetRegion(shell.Region).IsVoid).Faces.ToArray();
            foreach (var fraction in new[] { .0875, .375, .6125, .875 })
            {
                var parameter = shared.Interval.Evaluate(fraction);
                var point = shared.Curve.Evaluate(parameter);
                await Assert.That(point.Z).IsEqualTo(-2.5).Within(1e-12);
                await Assert.That(new Vector2d(point.X, point.Y).Length).IsEqualTo(15).Within(1e-12);
                var first = result.TryGetEdgeUseFaceFrame(uses[0], parameter,
                    material.Single(use => use.Face == uses[0].Face), out var a);
                var second = result.TryGetEdgeUseFaceFrame(uses[1], parameter,
                    material.Single(use => use.Face == uses[1].Face), out var b);
                await Assert.That(first && second).IsTrue();
                await Assert.That(a.Normal.Direction.Dot(b.Normal.Direction)).IsEqualTo(1).Within(1e-12);
            }
        }

        // Higher equal radii intersect on the original wall and leave no certified common tangent equator.
        var overflow = BrepOperations.TryRoundSelectedEdges(stock, [new(new(2), 2.5001), new(new(1), 2.5001)],
            out var refused, out var created);
        await Assert.That(overflow).IsFalse();
        await Assert.That(refused is null && created.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }
}
