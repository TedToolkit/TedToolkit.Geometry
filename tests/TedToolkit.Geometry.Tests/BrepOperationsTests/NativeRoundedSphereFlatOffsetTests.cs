// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays SolidCore issue_22811_moved_flat_of_rounded_ball.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeRoundedSphereFlatOffsetTests
{
    private const double Radius = 10;
    private const double Round = 1;
    private const double Height = 6;
    private const double Reach = 1e-7;

    /// <summary>Moves the native flat and both halves of its round at their original minor radius.</summary>
    [Test]
    [Arguments(10d, 6d, 1d, 1d)]
    [Arguments(10d, 6d, 1d, -1d)]
    [Arguments(10d, 0d, 1d, 1d)]
    [Arguments(10d, 0d, 1d, -1d)]
    [Arguments(10d, -6d, 1d, 1d)]
    [Arguments(2d, 1.2d, .16d, .19d)]
    [Arguments(2d, 1.2d, .16d, -.19d)]
    public async Task Should_follow_the_two_rounds_of_the_native_flat(double radius, double height, double round, double distance)
    {
        var (stock, flat) = CreateStock(radius, height, round);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(source);
        await Check(stock, radius, height, round);

        var moved = stock.OffsetFaces([flat], distance);
        var portable = BrepOperations.OffsetFaces(source, [flat], distance);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var replay = BrepConverter.ToKernel(portable, validateTopology: true);
        await Check(moved, radius, height + distance, round);
        await Check(replay, radius, height + distance, round);
        var oldPole = FindPole(stock, radius);
        var newPole = FindPole(replay, radius);
        await Assert.That((newPole.Point, newPole.Tolerance)).IsEqualTo((oldPole.Point, oldPole.Tolerance));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Identifies the two followed halves and their edges by boundary roles after reordering the operand.</summary>
    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_record_the_signed_halves_and_seams_of_the_rounded_flat(double distance)
    {
        var (stock, flat) = CreateStock();
        var source = ReverseFaceAndEdgeStorage(BrepConverter.ToRecordWithRadialUses(stock));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var before = BrepConverter.ToKernel(source, validateTopology: true);
        var selected = new BrepFaceId(source.Faces.Length - 1 - flat.Index);
        var snapshot = JsonSerializer.Serialize(source);

        var result = BrepOperations.OffsetFacesWithHistory(source, [selected], distance);
        var ordinary = BrepOperations.OffsetFaces(source, [selected], distance);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        result.History.ValidateCounts(new(4, 7), [new(4, 7)]);
        var after = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(after.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(after.CheckOutwardSolid().IsOutward).IsTrue();

        var sourceFaces = Enumerable.Range(0, before.Faces.Length).ToDictionary(i => ReadFaceRole(before.GetFace(new(i))));
        var sourceEdges = Enumerable.Range(0, before.Edges.Length).ToDictionary(i => ReadEdgeRole(before, i));
        for (var i = 0; i < after.Faces.Length; i++)
        {
            var role = ReadFaceRole(after.GetFace(new(i)));
            var history = result.History.Faces[i];
            await Assert.That(history.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, sourceFaces[role]));
            await Assert.That(history.Change).IsEqualTo(role == FaceRole.Flat ? BrepHistoryChange.Modified : BrepHistoryChange.Kept);
        }
        for (var i = 0; i < after.Edges.Length; i++)
        {
            var history = result.History.Edges[i];
            await Assert.That(history.Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, sourceEdges[ReadEdgeRole(after, i)]));
            var owners = after.GetRadialEdgeUses(new(i)).ToArray().Select(use => use.Face.Index).Distinct().Order();
            await Assert.That(history.Faces.SequenceEqual(owners)).IsTrue();
        }
    }

    /// <summary>Reports the distance to the stationary sphere's far pole before making a change.</summary>
    [Test]
    public async Task Should_report_when_the_rounded_flat_passes_the_sphere_pole()
    {
        var (stock, flat) = CreateStock();
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(source);

        var typed = await Assert.That(() => stock.OffsetFaces([flat], 5)).Throws<BrepOffsetPastSideException>();
        var portable = await Assert.That(() => BrepOperations.OffsetFaces(source, [flat], 5)).Throws<BrepOffsetPastSideException>();
        var reordered = ReverseFaceAndEdgeStorage(source);
        var trackedFlat = new BrepFaceId(source.Faces.Length - 1 - flat.Index);
        var tracked = await Assert.That(() => BrepOperations.OffsetFacesWithHistory(reordered, [trackedFlat], 5))
            .Throws<BrepOffsetPastSideException>();
        await Assert.That(typed?.Face).IsEqualTo(flat);
        await Assert.That(typed?.Distance).IsEqualTo(5d);
        await Assert.That(typed?.LargestDistance is double limit && Math.Abs(limit - 4) < Reach).IsTrue();
        await Assert.That(portable?.LargestDistance).IsEqualTo(typed?.LargestDistance);
        await Assert.That(tracked?.Face).IsEqualTo(trackedFlat);
        await Assert.That(tracked?.Distance).IsEqualTo(typed?.Distance);
        await Assert.That(tracked?.LargestDistance).IsEqualTo(typed?.LargestDistance);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private enum FaceRole { Sphere, Flat, PositiveRound, NegativeRound }

    private static FaceRole ReadFaceRole(BrepFace face) => face.SurfaceLabel switch
    {
        SphereFaceLabel => FaceRole.Sphere,
        TorusFaceLabel when face.Surface.Evaluate(face.Surface.ActiveSurfaceBounds.Midpoint.X,
            face.Surface.ActiveSurfaceBounds.Midpoint.Y).Y > 0 => FaceRole.PositiveRound,
        TorusFaceLabel => FaceRole.NegativeRound,
        _ when face.Plane is not null => FaceRole.Flat,
        _ => throw new InvalidOperationException("The fixture contains an unexpected support."),
    };

    private static (FaceRole First, FaceRole Second, int RibSide) ReadEdgeRole(Brep body, int index)
    {
        var id = new BrepEdgeId(index);
        var owners = body.GetRadialEdgeUses(id).ToArray().Select(use => ReadFaceRole(body.GetFace(use.Face))).Order().ToArray();
        var edge = body.GetEdge(id);
        var side = owners is [FaceRole.PositiveRound, FaceRole.NegativeRound]
            ? Math.Sign(edge.Curve.Evaluate(edge.Interval.Midpoint).X) : 0;
        return (owners[0], owners[1], side);
    }

    private static BrepRecord ReverseFaceAndEdgeStorage(BrepRecord record) => record with
    {
        Faces = [..record.Faces.Reverse()],
        Edges = [..record.Edges.Reverse().Select(edge => edge with
        {
            Uses = [..edge.Uses!.Value.Select(use => use with { Face = record.Faces.Length - 1 - use.Face })],
        })],
        Loops = [..record.Loops.Select(loop => loop with
        {
            Trims = [..loop.Trims.Select(trim => trim with
            {
                Edge = trim.Edge is int id ? record.Edges.Length - 1 - id : null,
            })],
        })],
        Shells = [..record.Shells.Select(shell => shell with
        {
            Faces = [..shell.Faces.Select(use => use with { Face = record.Faces.Length - 1 - use.Face })],
            WireEdges = [..shell.WireEdges.Select(id => record.Edges.Length - 1 - id)],
        })],
    };

    private static (Brep Body, BrepFaceId Flat) CreateStock(double radius = Radius, double height = Height, double round = Round)
    {
        if (!ExactRoundBuilder.TryBuildRoundedFlatSphere(new(Frame3d.Identity, radius), height, round, Brep.DefaultTolerance,
                default, out var stock))
            throw new InvalidOperationException("The native rounded spherical flat could not be constructed.");
        return (stock, new(1));
    }

    private static async Task Check(Brep body, double radius, double height, double round)
    {
        var result = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(result.IsValid).IsTrue().Because(string.Join(" | ", result.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 7, 5));
        var center = height - round;
        var major = Math.Sqrt((radius - round) * (radius - round) - center * center);
        var sphereStation = radius * center / (radius - round);
        var sphereRim = radius * major / (radius - round);
        await Assert.That(body.GetFace(new(1)).Plane is { } disk && Math.Abs(disk.Origin.Z - height) <= Reach).IsTrue();
        await Assert.That(body.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<SphereFaceLabel>().Single())
            .IsEqualTo(new SphereFaceLabel(Frame3d.Identity, radius));
        var bands = body.Faces.ToArray().Select((face, index) => (face, index))
            .Where(pair => pair.face.SurfaceLabel is TorusFaceLabel).ToArray();
        await Assert.That(bands.Length).IsEqualTo(2);
        foreach (var (face, index) in bands)
        {
            var label = (TorusFaceLabel)face.SurfaceLabel!;
            await Assert.That(label.MinorRadius).IsEqualTo(round).Within(Reach);
            await Assert.That(label.MajorRadius).IsEqualTo(major).Within(Reach);
            await Assert.That(label.Frame.Origin.Z).IsEqualTo(center).Within(Reach);
            await Assert.That(face.Surface.LiesOnAnalyticSupport(new ToroidalSurface3d(label.Frame, major, round))).IsTrue();
            var edges = body.GetFaceEdgeIds(new(index));
            var sphere = edges.Single(id => Owns(id, 0));
            var cap = edges.Single(id => Owns(id, 1));
            await Assert.That(AtStation(body.GetEdge(sphere), sphereRim, sphereStation)).IsTrue();
            await Assert.That(AtStation(body.GetEdge(cap), major, height)).IsTrue();
            await Assert.That(body.TryBoundEdgeTrimGap(sphere, Reach, out _) && body.TryBoundEdgeTrimGap(cap, Reach, out _)).IsTrue();
        }
        var shared = body.GetFaceEdgeIds(new(bands[0].index)).Intersect(body.GetFaceEdgeIds(new(bands[1].index))).ToArray();
        await Assert.That(shared.Length).IsEqualTo(2);
        await Assert.That(shared.All(id => body.TryBoundEdgeTrimGap(id, Reach, out _))).IsTrue();

        var want = ClosedVolume(radius, height, round);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(want).Within(want * 1e-9);

        bool Owns(BrepEdgeId edge, int face) => body.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face.Index == face);

        static bool AtStation(BrepEdge edge, double railRadius, double z) => new[] { 0d, .25, .5, .75, 1 }.All(fraction =>
        {
            var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
            return Math.Abs(point.Z - z) <= Reach && Math.Abs(double.Hypot(point.X, point.Y) - railRadius) <= Reach;
        });
    }

    private static BrepVertex FindPole(Brep body, double radius) => body.Vertices.ToArray().Single(vertex => vertex.Point.Z == -radius);

    private static double ClosedVolume(double radius, double h, double round)
    {
        var center = h - round;
        var major = Math.Sqrt((radius - round) * (radius - round) - center * center);
        var station = radius * center / (radius - round);
        return Math.PI * (SpherePrimitive(station) - SpherePrimitive(-radius) + RoundPrimitive(round) - RoundPrimitive(station - center));

        double SpherePrimitive(double z) => radius * radius * z - z * z * z / 3;
        double RoundPrimitive(double u) => major * major * u + major * (u * Math.Sqrt(Math.Max(0, round * round - u * u)) +
            round * round * Math.Asin(u / round)) + round * round * u - u * u * u / 3;
    }
}
