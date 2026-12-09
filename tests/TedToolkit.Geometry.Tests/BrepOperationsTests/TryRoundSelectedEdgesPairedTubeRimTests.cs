// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the saved tube from SolidCore gallery #1191 and its independently measured result.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesPairedTubeRimTests
{
    /// <summary>Rounds both top rims on their own guides and leaves the opposite annular cap and rims intact.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_both_tube_rims_in_either_selection_order(bool innerFirst)
    {
        var stock = ReadStock();
        var preserved = JsonSerializer.Serialize(stock);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var outer = new BrepEdgeRound(new(2), 2);
        var inner = new BrepEdgeRound(new(4), 2);
        BrepEdgeRound[] picks = innerFirst ? [inner, outer] : [outer, inner];
        if (!BrepOperations.TryRoundSelectedEdges(stock, picks, out var record, out var roundFaces))
            throw new InvalidOperationException("Both independent contacts on the archived tube should be rounded.");

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var report = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((6, 10, 6));
        await Assert.That(roundFaces.SequenceEqual([new BrepFaceId(4), new BrepFaceId(5)])).IsTrue();
        await CheckRound(record, result, stock, roundFaces[0], sourceRim: 2, major: 16.5);
        await CheckRound(record, result, stock, roundFaces[1], sourceRim: 4, major: 13.5);

        foreach (var index in new[] { 0, 3 })
        {
            var held = record.Edges[index];
            await Assert.That(held.Start).IsEqualTo(0d);
            await Assert.That(held.End).IsEqualTo(31d).Within(1e-9);
            await Assert.That(held.NativeCarrier?.Kind).IsEqualTo((NativeEdgeCarrierKind?)NativeEdgeCarrierKind.BareLine);
            await Assert.That(held.NativeCarrier?.BareLineBasis).IsEqualTo(stock.Edges[index].NativeCarrier?.BareLineBasis);
            await Assert.That(result.TryBoundEdgeTrimGap(new(index), 1e-8, out _)).IsTrue();
        }

        foreach (var index in new[] { 1, 5 })
        {
            await Assert.That(JsonSerializer.Serialize(record.Edges[index])).IsEqualTo(JsonSerializer.Serialize(stock.Edges[index]));
            var vertex = stock.Edges[index].StartVertex!.Value;
            await Assert.That(record.Vertices[vertex]).IsEqualTo(stock.Vertices[vertex]);
        }
        await Assert.That(JsonSerializer.Serialize(record.Faces[2])).IsEqualTo(JsonSerializer.Serialize(stock.Faces[2]));
        foreach (var loop in stock.Faces[2].Loops)
            await Assert.That(JsonSerializer.Serialize(record.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(stock.Loops[loop]));
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(preserved);

        // Integrate the untouched cylindrical band and the upper two quarter-circle meridians.
        const double outside = 18.5, bore = 11.5, outerMajor = 16.5, innerMajor = 13.5, height = 33, radius = 2;
        const double originalSection = outside * outside - bore * bore;
        const double finalSection = outerMajor * outerMajor - innerMajor * innerMajor;
        var volume = Math.PI * ((height - radius) * originalSection + radius * finalSection +
            Math.PI * radius * radius * (outerMajor + innerMajor) / 2);
        var area = Math.PI * (originalSection + finalSection) + Math.Tau * (height - radius) * (outside + bore) +
            Math.PI * Math.PI * radius * (outerMajor + innerMajor);
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(volume).Within(3e-5);
        await Assert.That(result.GetSurfaceArea(1e-9)).IsEqualTo(area).Within(1e-5);
        foreach (var (radial, z, material) in new[] { (12d, 32.8, false), (18d, 32.8, false), (15d, 32.8, true),
                     (12d, 30d, true), (18d, 30d, true), (10d, 30d, false), (19d, 30d, false) })
        {
            var point = new Point3d(.6 * radial, .8 * radial, z);
            await Assert.That(result.ClassifyPoint(point, includeBoundary: false).Region == new BrepRegionId(1)).IsEqualTo(material);
        }
    }

    /// <summary>Refuses touching, overlapping, and opposite-end contacts atomically.</summary>
    [Test]
    [Arguments(4, 3.5, 3.5)]
    [Arguments(4, 4d, 4d)]
    [Arguments(5, 2d, 2d)]
    public async Task Should_refuse_pairs_without_two_separated_contacts_on_one_cap(int inner, double outerRadius, double innerRadius)
    {
        var stock = ReadStock();
        var before = JsonSerializer.Serialize(stock);
        var first = new BrepEdgeRound(new(2), outerRadius);
        var second = new BrepEdgeRound(new(inner), innerRadius);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [first, second], out var result, out var faces)).IsFalse();
        await Assert.That(result is null && faces.IsEmpty).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [second, first], out result, out faces)).IsFalse();
        await Assert.That(result is null && faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    /// <summary>Preserves the single selection and cancellation contracts and refuses mass on a split rim.</summary>
    [Test]
    public async Task Should_preserve_the_selection_contract_and_refuse_an_attributed_rim()
    {
        var stock = ReadStock();
        var outer = new BrepEdgeRound(new(2), 2);
        var inner = new BrepEdgeRound(new(4), 2);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [outer], out var result, out var faces)).IsFalse();
        await Assert.That(result is null && faces.IsEmpty).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [inner], out result, out faces)).IsFalse();
        await Assert.That(result is null && faces.IsEmpty).IsTrue();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(stock, [outer, inner], out _, out _, new(canceled: true)))
            .Throws<OperationCanceledException>();
        var attributed = stock with { Edges = stock.Edges.SetItem(2, stock.Edges[2] with { MassAttribute = new(.002, .3) }) };
        var source = BrepConverter.ToKernel(attributed, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(attributed, [outer, inner], out result, out faces)).IsFalse();
        await Assert.That(result is null && faces.IsEmpty).IsTrue();
    }

    private static async Task CheckRound(BrepRecord record, Brep result, BrepRecord source, BrepFaceId face, int sourceRim, double major)
    {
        var old = source.Edges[sourceRim];
        var named = (CircleRecord)old.CurveLabel!;
        var moved = (CircleRecord)record.Edges[sourceRim].CurveLabel!;
        await Assert.That((moved.XAxis, moved.YAxis)).IsEqualTo((named.XAxis, named.YAxis));
        var torus = (TorusSurfaceRecord)record.Faces[face.Index].SurfaceLabel!;
        await Assert.That(torus.MajorRadius).IsEqualTo(major).Within(1e-8);
        await Assert.That(torus.MinorRadius).IsEqualTo(2d).Within(1e-8);
        await Assert.That(torus.Frame.Origin.Z).IsEqualTo(31d).Within(1e-8);
        var heldKnots = ((HomogeneousSplineCurveRecord)old.Curve).Knots;
        await Assert.That(record.Faces[face.Index].Surface!.KnotsU.SequenceEqual(heldKnots)).IsTrue();

        var round = result.GetFace(face);
        await Assert.That(round.Loops.Length).IsEqualTo(1);
        var ring = result.GetLoop(round.Loops[0]).Edges.ToArray();
        var rails = ring.Where(use => result.GetEdge(use.Edge) is { StartVertex: { } start, EndVertex: { } end } && start == end).ToArray();
        await Assert.That(rails.Length).IsEqualTo(2);
        var seam = ring.Select(use => use.Edge).Distinct().Single(edge => rails.All(use => use.Edge != edge));
        var seamUses = result.GetRadialEdgeUses(seam).ToArray();
        await Assert.That(seamUses is [var a, var b] && a.Face == face && b.Face == face && a.IsUpper != b.IsUpper).IsTrue();
        await Assert.That(result.TryBoundEdgeTrimGap(seam, 1e-8, out _)).IsTrue();
        var owners = new HashSet<int>();
        foreach (var use in rails)
        {
            var rail = result.GetEdge(use.Edge);
            var radial = result.GetRadialEdgeUses(use.Edge).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That((radial[0].IsUpper ^ MaterialFaceIsReversed(radial[0].Face)) !=
                (radial[1].IsUpper ^ MaterialFaceIsReversed(radial[1].Face))).IsTrue();
            owners.Add(radial.Single(side => side.Face != face).Face.Index);
            await Assert.That((rail.Interval.Min, rail.Interval.Max)).IsEqualTo((old.Start, old.End));
            await Assert.That(result.TryBoundEdgeTrimGap(use.Edge, 1e-8, out _)).IsTrue();
            foreach (var fraction in new[] { 0d, .17, .36, .67, .91, 1d })
            {
                var n = MaterialNormal(radial[0], fraction);
                var m = MaterialNormal(radial[1], fraction);
                await Assert.That(n.Dot(m)).IsGreaterThan(1 - 1e-9);
            }
        }
        await Assert.That(owners.SetEquals([sourceRim == 2 ? 0 : 1, 3])).IsTrue();

        Vector3d MaterialNormal(BrepEdgeUseReference use, double intrinsic)
        {
            var side = result.GetFace(use.Face);
            var trim = result.GetLoop(side.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var uv = result.EvaluateParameterTrim(trim, trim.IsReversed ? 1 - intrinsic : intrinsic);
            if (!side.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal))
                throw new InvalidOperationException("A regular round rail should have two surface normals.");
            return MaterialFaceIsReversed(use.Face) ? normal.Scale(-1) : normal;
        }

        bool MaterialFaceIsReversed(BrepFaceId id)
        {
            var owner = record.Regions[1].Shells.Single();
            var occurrence = record.Shells[owner.Shell].Faces.Single(item => item.Face == id.Index);
            return occurrence.IsReversed ^ owner.IsReversed;
        }
    }

    private static BrepRecord ReadStock()
    {
        const string name = "1191-fillet-both-rims-of-a-tube-top.bodies.json.gz";
        const string hash = "4425D31BCE05FAA9411BC71F7A39131317E772AC301544E80686E1DD4A7637A8";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The saved #1191 tube differs from the pinned archive.");
        input.Position = 0;
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b2"));
    }
}
