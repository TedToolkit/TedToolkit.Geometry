// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Migrates the eight-gap sweep of SolidCore Ops #19689.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedToroidalNotchTests
{
    private const double Radius = .084;
    private const double ClosestTolerance = 1e-7;

    /// <summary>Rounds both cap loops and the notch, preserving one closed solid and the native volume envelope.</summary>
    [Test]
    [Arguments(9e-5)]
    [Arguments(.01)]
    [Arguments(.05)]
    [Arguments(.055702)]
    [Arguments(.057702)]
    [Arguments(.065)]
    [Arguments(.1)]
    [Arguments(2.33)]
    public async Task Should_round_both_cap_loops_at_the_pinned_notch_gap(double gap)
    {
        var (sharp, stock, cap, chain) = CreateStock(gap);
        var rounds = chain.Select(id => new BrepEdgeRound(id, Radius)).ToArray();

        await Assert.That(chain.ToHashSet().SetEquals(stock.GetFaceEdgeIds(cap))).IsTrue();
        if (!BrepOperations.TryRoundSelectedEdges(sharp, rounds, out var roundedRecord, out var added))
            throw new InvalidOperationException($"The selected cap round was refused at notch gap {gap:R}.");
        roundedRecord.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(roundedRecord, validateTopology: true);
        await Assert.That(added.Length).IsEqualTo(3);
        await Assert.That(added.Select(id => id.Index).SequenceEqual(Enumerable.Range(stock.Faces.Length, 3))).IsTrue();
        await Assert.That(rounded.Faces.Length).IsEqualTo(stock.Faces.Length + 3);
        await Assert.That(rounded.GetFace(cap).Loops.Length).IsEqualTo(2);
        await Assert.That(rounded.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(rounded.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(rounded.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(rounded.GetVolume(1e-6)).IsEqualTo(6.3503282).Within(2.3157e-3);
    }

    /// <summary>Preserves the sharp stock when one member of the complete cap round is omitted.</summary>
    [Test]
    public async Task Should_refuse_when_one_piece_of_the_notched_cap_chain_is_missing()
    {
        var (sharp, stock, cap, chain) = CreateStock(9e-5);
        var rounds = chain[..^1].Select(id => new BrepEdgeRound(id, Radius)).ToArray();

        await Assert.That(chain.ToHashSet().SetEquals(stock.GetFaceEdgeIds(cap))).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(sharp, rounds, out var rounded, out var added)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        sharp.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static (BrepRecord Record, Brep Stock, BrepFaceId Cap, BrepEdgeId[] Chain) CreateStock(double gap)
    {
        const double major = 1.8;
        const double minor = .6;
        const double notch = .07;
        var rim = major + minor;
        var phi = Math.Asin((gap + notch) / rim);
        var (sin, cos) = Math.SinCos(phi);
        var heading = new Vector3d(cos, sin, 0);
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, major, minor);
        var below = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-3.4, -3.4, -1.6)), 6.8, 6.8, 1.6);
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(heading.Scale(rim)), notch, .3);
        var half = BrepOperations.Boolean(Record(torus), Record(below), BrepBooleanOperation.Difference);
        var sharp = BrepOperations.Boolean(half, Record(cylinder), BrepBooleanOperation.Difference);
        var stock = BrepConverter.ToKernel(sharp, validateTopology: true);
        var cap = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => stock.GetFace(id) is { Plane: not null, Loops.Length: 2 });
        var inner = Pick(new(0, -(major - minor), 0));
        var outer = Pick(new(0, -rim, 0));
        var bottomOfNotch = Pick(new((rim - notch) * cos, (rim - notch) * sin, 0));
        var chain = stock.FindTangentEdgeChain([inner, outer, bottomOfNotch], 2 * Math.PI / 180);
        return (sharp, stock, cap, chain.Members.ToArray());

        BrepEdgeId Pick(Point3d point) => Enumerable.Range(0, stock.Edges.Length).Select(i => new BrepEdgeId(i))
            .Select(id => (Id: id, Hit: stock.ClosestPointOnEdge(id, point, ClosestTolerance)))
            .Where(item => item.Hit is { Distance: <= ClosestTolerance })
            .OrderBy(item => item.Hit!.Value.Distance)
            .ThenBy(item => item.Id.Index)
            .First().Id;
    }

    private static BrepRecord Record(Brep body) => BrepConverter.ToRecordWithRadialUses(body);
}