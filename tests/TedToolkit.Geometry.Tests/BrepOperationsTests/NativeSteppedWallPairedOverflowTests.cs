// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeSteppedWallPairedOverflowTests
{
    /// <summary>Retains both exact caps and the original wall-foot clock during the two selected rounds.</summary>
    [Test]
    [Arguments(2.5, false)]
    [Arguments(3d, true)]
    [Arguments(4.5, false)]
    [Arguments(5d, true)]
    [Arguments(6d, false)]
    public async Task Should_round_both_native_stepped_wall_grips(double radius, bool ledgeFirst)
    {
        const string name = "12342-round-wall-edge-r5-past-the-wall-refused.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("752616FCD85ECE06E5E122EB0892D581E88F3F397171E1BF8ED6C76702340B48");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b1"));
        var snapshot = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var sourceRecord = BrepConverter.ToRecordWithRadialUses(source);
        BrepEdgeRound wall = new(new(0), radius), ledge = new(new(2), radius);
        await Assert.That(source.GetEdge(wall.Edge).Curve.Evaluate(.5)).IsEqualTo(new Point3d(20, 20, -19));
        await Assert.That(source.GetEdge(ledge.Edge).Curve.Evaluate(.5)).IsEqualTo(new Point3d(23, 20, -45));
        if (!BrepOperations.TryRoundSelectedEdges(input, ledgeFirst ? [ledge, wall] : [wall, ledge],
                out var portable, out var made))
            throw new InvalidOperationException($"The recorded wall and ledge must both round at R{radius}.");

        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(ExpectedVolume(radius)).Within(1e-5);
        await Assert.That(made.Length).IsEqualTo(2);
        await Assert.That(made[0].Index < made[1].Index).IsTrue();
        var wallFace = made.Single(id => AxialExtent(result.GetFace(id)).Max > 0);
        var ledgeFace = made.Single(id => AxialExtent(result.GetFace(id)).Min < -45);
        var wallExtent = AxialExtent(result.GetFace(wallFace));
        var ledgeExtent = AxialExtent(result.GetFace(ledgeFace));
        await Assert.That(wallExtent.Min).IsEqualTo(-40d).Within(1e-8);
        await Assert.That(wallExtent.Max).IsEqualTo(2d).Within(1e-8);
        await Assert.That(ledgeExtent.Min).IsEqualTo(-50d).Within(1e-8);
        await Assert.That(ledgeExtent.Max).IsEqualTo(-40d).Within(1e-8);
        await Assert.That(result.GetFace(wallFace).SurfaceLabel is CylinderFaceLabel wallLabel && wallLabel.Radius == radius)
            .IsTrue();
        await Assert.That(result.GetFace(ledgeFace).SurfaceLabel is CylinderFaceLabel ledgeLabel && ledgeLabel.Radius == radius)
            .IsTrue();

        await Assert.That(OwnsStepArc(result, wallFace)).IsTrue();
        await Assert.That(OwnsStepArc(result, ledgeFace)).IsTrue();
        await AssertTransferredTrim(14, 1 - radius / 40, new Point3d(20, 20 - radius, -40));
        if (radius < 3)
            await AssertTransferredTrim(1, (3 - radius) / 3, new Point3d(23 - radius, 20, -40));
        else
        {
            var stepBasis = sourceRecord.Edges[1].Curve as SegmentRecord ??
                throw new InvalidOperationException("The recorded step edge needs its authored line basis.");
            await Assert.That(portable.Edges.Any(edge => edge.Curve == stepBasis ||
                edge.NativeCarrier?.BareLineBasis == stepBasis)).IsFalse();
            var tips = Enumerable.Range(0, result.Vertices.Length).Select(index => new BrepVertexId(index))
                .Where(id => result.GetVertex(id).Point == new Point3d(20, 20, -40)).ToArray();
            await Assert.That(tips.Length).IsEqualTo(radius == 3 ? 1 : 0);
            if (radius == 3)
                await Assert.That(result.Edges.ToArray().Count(edge => edge.StartVertex == tips[0] || edge.EndVertex == tips[0]))
                    .IsEqualTo(3);
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

        async Task AssertTransferredTrim(int index, double cut, Point3d contact)
        {
            var basis = sourceRecord.Edges[index].Curve as SegmentRecord ??
                throw new InvalidOperationException($"The recorded edge {index} needs its authored line basis.");
            var retained = Enumerable.Range(0, portable.Edges.Length)
                .Single(candidate => portable.Edges[candidate].NativeCarrier is
                    { Kind: NativeEdgeCarrierKind.BareLine, BareLineBasis: var held } && held == basis);
            var id = new BrepEdgeId(retained);
            var edge = result.GetEdge(id);
            await Assert.That(edge.Interval.Min).IsEqualTo(0d);
            await Assert.That(edge.Interval.Max).IsEqualTo(cut).Within(1e-12);
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(contact).Length).IsLessThan(1e-8);
            await Assert.That(result.TryBoundEdgeTrimGap(id, 1e-8, out _)).IsTrue();
            var occurrences = result.GetRadialEdgeUses(id).ToArray();
            await Assert.That(occurrences.Length).IsEqualTo(2);
            var originalUses = source.GetRadialEdgeUses(new(index)).ToArray();
            foreach (var use in occurrences)
            {
                var oldUse = originalUses.Single(original => original.Face == use.Face);
                var oldFace = sourceRecord.Faces[oldUse.Face.Index];
                var newFace = portable.Faces[use.Face.Index];
                var oldTrim = sourceRecord.Loops[oldFace.Loops[oldUse.LoopIndex]].Trims[oldUse.TrimIndex];
                var newTrim = portable.Loops[newFace.Loops[use.LoopIndex]].Trims[use.TrimIndex];
                await Assert.That(newFace.Plane).IsEqualTo(oldFace.Plane);
                await Assert.That(JsonSerializer.Serialize(newTrim.ParameterCurve))
                    .IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
                await Assert.That((newTrim.ParameterInterval?.Start, newTrim.ParameterInterval?.End))
                    .IsEqualTo(((double?)edge.Interval.Min, (double?)edge.Interval.Max));
            }
        }

        static bool OwnsStepArc(Brep result, BrepFaceId round) => result.GetLoop(result.GetFace(round).Loops[0])
            .Edges.ToArray().Count(use => result.GetRadialEdgeUses(use.Edge).ToArray().Any(radial => radial.Face.Index == 7)) == 1;

        static (double Min, double Max) AxialExtent(BrepFace face)
        {
            var controls = face.NurbsForm.ControlPoints.ToArray();
            return (controls.Min(point => point.Z), controls.Max(point => point.Z));
        }

        // Same sectional integral as the pinned native paired regression.
        static double ExpectedVolume(double r)
        {
            if (r < 4)
                return 9520 - 52 * (1 - Math.PI / 4) * r * r;
            var wall = 42 * (4 * r - (DiskIntegral(r) - DiskIntegral(r - 4)));
            var ledge = 10 * (1 - Math.PI / 4) * r * r;
            return 9520 - wall - ledge;

            double DiskIntegral(double u) => .5 * (u * Math.Sqrt(Math.Max(0, r * r - u * u)) + r * r * Math.Asin(u / r));
        }
    }
}
