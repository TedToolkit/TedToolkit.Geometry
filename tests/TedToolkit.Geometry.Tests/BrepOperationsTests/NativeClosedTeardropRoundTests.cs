// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the teardrop prism in SolidCore's issue_2349_closed_angle.rs.

using System.Security.Cryptography;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeClosedTeardropRoundTests
{
    /// <summary>Closes the two halves of a round at the teardrop tip while retaining the wall seam and bottom rim.</summary>
    [Test]
    public async Task Should_mitre_the_round_when_a_closed_teardrop_rim_meets_itself_at_an_angle()
    {
        const double radius = 0.5;
        const double endpointTolerance = 1e-12;
        const string hash = "7C321D88854D3AFCF29A8C1FD9C465889FD7968A51168DF64F8608B1C33F4011";
        var fixture = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "issue_2349_teardrop.smb"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(fixture))).IsEqualTo(hash);

        var stock = BrepConverter.ToRecordWithRadialUses(LegacyBrepFileReader.Read(fixture, LegacyDatabaseEncoding.Ascii));
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        BrepEdgeId selected = new(0);
        var oldSeam = source.GetEdge(new(1));
        var oldBottom = source.GetEdge(new(2));

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, [new(selected, radius)], out var rounded, out var roundFaces);
        await Assert.That(accepted).IsTrue();
        var record = rounded ?? throw new InvalidOperationException("The selected rim must produce a closed mitred round.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.Faces.Length).IsEqualTo(5);
        await Assert.That(roundFaces.Length).IsEqualTo(2);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();

        var wallTip = new Point3d(0, 0, 10 - radius);
        var edgeIds = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var capRails = edgeIds.Where(id => result.GetRadialEdgeUses(id) is [var a, var b] &&
            (roundFaces.Contains(a.Face) && result.GetFace(b.Face).Plane is not null ||
             roundFaces.Contains(b.Face) && result.GetFace(a.Face).Plane is not null)).ToArray();
        await Assert.That(capRails.Length).IsEqualTo(2);
        foreach (var id in capRails)
            await Assert.That(result.TryBoundEdgeTrimGap(id, result.Tolerance, out _)).IsTrue().Because($"cap rail {id.Index}");
        var seamId = edgeIds.Single(id => SameCarrier(oldSeam, result.GetEdge(id)));
        var seam = result.GetEdge(seamId);
        await Assert.That(seam.Interval.Min).IsEqualTo(.05).Within(endpointTolerance);
        await Assert.That(seam.Interval.Max).IsEqualTo(oldSeam.Interval.Max);
        await Assert.That(seam.Curve.Evaluate(seam.Interval.Min).OffsetFrom(wallTip).Length).IsEqualTo(0).Within(endpointTolerance);
        var tip = seam.StartVertex ?? throw new InvalidOperationException("The shortened seam must have a wall tip vertex.");
        await Assert.That(result.GetVertex(tip).Point.OffsetFrom(wallTip).Length).IsEqualTo(0).Within(endpointTolerance);
        var seamUses = result.GetRadialEdgeUses(seamId).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        await Assert.That(seamUses[0].Face).IsEqualTo(seamUses[1].Face);
        await Assert.That(seamUses[0].IsUpper != seamUses[1].IsUpper).IsTrue();

        var bottomId = edgeIds.Single(id => SameCarrier(oldBottom, result.GetEdge(id)));
        var bottom = result.GetEdge(bottomId);
        await Assert.That(bottom.Interval).IsEqualTo(oldBottom.Interval);
        await Assert.That(bottom.StartVertex == bottom.EndVertex && bottom.StartVertex == seam.EndVertex).IsTrue();
        var bottomUses = result.GetRadialEdgeUses(bottomId).ToArray();
        await Assert.That(bottomUses.Length).IsEqualTo(2);
        await Assert.That(bottomUses.Count(use => use.Face == seamUses[0].Face)).IsEqualTo(1);
        await Assert.That(bottomUses.All(use => !roundFaces.Contains(use.Face))).IsTrue();

        var shared = edgeIds.Where(id => result.GetRadialEdgeUses(id) is [var a, var b] &&
            a.Face != b.Face && roundFaces.Contains(a.Face) && roundFaces.Contains(b.Face)).ToArray();
        await Assert.That(shared.Length).IsEqualTo(2);
        foreach (var id in shared)
        {
            var uses = result.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses[0].IsUpper != uses[1].IsUpper).IsTrue();
        }
        var mitre = shared.Select(result.GetEdge).Single(edge => edge.StartVertex == tip || edge.EndVertex == tip);
        var capTip = (mitre.StartVertex == tip ? mitre.EndVertex : mitre.StartVertex) ??
            throw new InvalidOperationException("The mitre must end on the top cap.");
        await Assert.That(result.GetVertex(capTip).Point.Z).IsEqualTo(10).Within(1e-6);
    }

    private static bool SameCarrier(BrepEdge former, BrepEdge current) =>
        former.Curve is BSplineCurve a && current.Curve is BSplineCurve b && a.Degree == b.Degree &&
        a.Knots.SequenceEqual(b.Knots) && a.ControlPoints.SequenceEqual(b.ControlPoints) && a.Weights.SequenceEqual(b.Weights);
}
