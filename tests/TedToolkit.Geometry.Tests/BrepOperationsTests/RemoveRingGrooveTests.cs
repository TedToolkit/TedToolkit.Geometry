// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RemoveRingGrooveTests
{
    /// <summary>Restores the three-face cylinder and retains its original cap charts and circular rims.</summary>
    [Test]
    public async Task Should_close_the_square_groove_between_equal_radius_cylinders()
    {
        // Source-constructed SQUARE case from issue_3218_defeature_limits.rs::ring_grooves.
        var (source, selected) = CreateShaft(5);
        var saved = JsonSerializer.Serialize(source);
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That((input.Faces.Length, input.Edges.Length, input.Vertices.Length)).IsEqualTo((7, 9, 6));
        await Assert.That(input.GetVolume(1e-9)).IsEqualTo(464 * Math.PI).Within(1e-6);
        var open = BrepConverter.ToKernel(BrepOperations.RemoveFaces(source, selected), validateTopology: true);
        await Assert.That(open.Faces.Length).IsEqualTo(4);
        await Assert.That(open.IsManifoldSolid).IsFalse();

        var canonical = source.CreateCanonicalPart();
        await Assert.That(canonical.SourceEdges.SequenceEqual(Enumerable.Range(0, source.Edges.Length))).IsFalse();
        var picks = selected.Select(id => new BrepFaceId(canonical.SourceFaces.IndexOf(id.Index))).ToArray();
        var removal = BrepOperations.RemoveRingGroove(canonical.Record, [picks[2], picks[0], picks[1]])
            ?? throw new InvalidOperationException("The complete stationary groove should close in canonical record order.");
        var healed = removal.Body;
        healed.ValidateTopology(requireMatchingTrimParameters: true);
        await VerifyHistory(removal, canonical.Record, picks);
        var body = BrepConverter.ToKernel(healed, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(500 * Math.PI).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(250 * Math.PI).Within(1e-6);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(saved);
        await Assert.That(BrepOperations.RemoveRingGroove(source, [selected[0], selected[1]])).IsNull();
    }

    /// <summary>Refuses a groove which separates stationary cylinders at different radii.</summary>
    [Test]
    public async Task Should_refuse_the_unequal_stationary_supports_without_changing_the_source()
    {
        var (source, selected) = CreateShaft(6);
        var saved = JsonSerializer.Serialize(source);
        await Assert.That(BrepOperations.RemoveRingGroove(source, selected)).IsNull();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(saved);
    }

    /// <summary>Restores the #3218 V-grooved shaft across both conical flanks.</summary>
    [Test]
    public async Task Should_close_the_vee_groove_and_refuse_the_outward_ridge()
    {
        var (source, selected) = CreateVeeShaft(4);
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That((input.Faces.Length, input.Edges.Length, input.Vertices.Length)).IsEqualTo((6, 9, 5));
        await Assert.That(input.GetVolume(1e-9)).IsEqualTo(1444d / 3 * Math.PI).Within(1e-6);
        await Assert.That(selected.Length).IsEqualTo(2);

        var canonical = source.CreateCanonicalPart();
        var picks = selected.Reverse().Select(id => new BrepFaceId(canonical.SourceFaces.IndexOf(id.Index))).ToArray();
        var removal = BrepOperations.RemoveRingGroove(canonical.Record, picks)
            ?? throw new InvalidOperationException("Both V groove flanks should close to one cylindrical band.");
        removal.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await VerifyHistory(removal, canonical.Record, picks);
        var body = BrepConverter.ToKernel(removal.Body, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(500 * Math.PI).Within(1e-6);
        await Assert.That(BrepOperations.RemoveRingGroove(canonical.Record, [picks[0]])).IsNull();

        var (ridge, ridgePicks) = CreateVeeShaft(6);
        await Assert.That(ridgePicks.Length).IsEqualTo(2);
        await Assert.That(BrepOperations.RemoveRingGroove(ridge, ridgePicks)).IsNull();
    }

    /// <summary>Restores the #3218 bore while retaining the R7 wall, its seam, and both annular caps.</summary>
    [Test]
    public async Task Should_close_the_square_bore_groove_and_keep_the_opposite_wall()
    {
        // Reverse the complete meridian, as the native fixture does for the inward wall.
        Point3d[] meridian =
        [
            new(7, 0, 0), new(7, 0, 20), new(3, 0, 20), new(3, 0, 12), new(4, 0, 12),
            new(4, 0, 8), new(3, 0, 8), new(3, 0, 0), new(7, 0, 0),
        ];
        var (source, selected) = CreateRingStock(meridian);
        var input = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That((input.Faces.Length, input.Edges.Length, input.Vertices.Length)).IsEqualTo((8, 12, 8));
        await Assert.That(input.GetVolume(1e-9)).IsEqualTo(772 * Math.PI).Within(1e-6);
        await Assert.That(selected.Length).IsEqualTo(3);
        var outerWall = Enumerable.Range(0, source.Faces.Length).Single(i =>
        {
            var face = input.GetFace(new(i));
            if (face.Loops.Length != 1 || input.GetLoop(face.Loops[0]).TrimCount != 4)
                return false;
            var point = face.Surface.ControlPoints[0];
            return Math.Abs(point.X * point.X + point.Y * point.Y - 49) < 1e-9;
        });
        var canonical = source.CreateCanonicalPart();
        var picks = selected.Reverse().Select(id => new BrepFaceId(canonical.SourceFaces.IndexOf(id.Index))).ToArray();
        var saved = JsonSerializer.Serialize(canonical.Record);
        var removal = BrepOperations.RemoveRingGroove(canonical.Record, picks)
            ?? throw new InvalidOperationException("The selected inward square groove should close.");
        removal.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await VerifyBoreHistory(removal, canonical.Record, picks, canonical.SourceFaces.IndexOf(outerWall));
        var body = BrepConverter.ToKernel(removal.Body, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 6, 4));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(800 * Math.PI).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(480 * Math.PI).Within(1e-6);
        await Assert.That(JsonSerializer.Serialize(canonical.Record)).IsEqualTo(saved);
    }

    private static (BrepRecord Record, BrepFaceId[] Faces) CreateShaft(double topRadius)
    {
        Point3d[] meridian =
        [
            default, new(5, 0, 0), new(5, 0, 8), new(4, 0, 8), new(4, 0, 12),
            new(topRadius, 0, 12), new(topRadius, 0, 20), new(0, 0, 20), default,
        ];
        return CreateRingStock(meridian);
    }

    private static (BrepRecord Record, BrepFaceId[] Faces) CreateVeeShaft(double troughRadius) =>
        CreateRingStock(
        [
            default, new(5, 0, 0), new(5, 0, 8), new(troughRadius, 0, 10), new(5, 0, 12),
            new(5, 0, 20), new(0, 0, 20), default,
        ]);

    private static (BrepRecord Record, BrepFaceId[] Faces) CreateRingStock(Point3d[] meridian)
    {
        var lines = meridian.Zip(meridian.Skip(1), (first, last) => new LineSegment3d(first, last).ToBSplineCurve()).ToArray();
        var body = BrepPrimitives.CreateRotationalSweep(lines, default, new(0, 0, 1), 360);
        var selected = Enumerable.Range(0, body.Faces.Length).Select(index => new BrepFaceId(index)).Where(id =>
        {
            var points = body.GetFace(id).Surface.ControlPoints.ToArray();
            return points.All(point => point.Z >= 7.5 && point.Z <= 12.5);
        }).ToArray();
        return (BrepConverter.ToRecordWithRadialUses(body), selected);
    }

    private static async Task VerifyHistory(BrepHistoryResult removal, BrepRecord source, BrepFaceId[] picked)
    {
        var output = removal.Body;
        var history = removal.History;
        history.ValidateCounts(new(output.Faces.Length, output.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var capSources = Enumerable.Range(0, source.Faces.Length).Where(index => IsCap(source, index)).ToArray();
        await Assert.That(capSources.Length).IsEqualTo(2);
        var wallSources = Enumerable.Range(0, source.Faces.Length).Except(capSources).Except(picked.Select(id => id.Index))
            .Select(index => BrepHistoryFaceOrigin.Face(0, index)).ToArray();
        await Assert.That(wallSources.Length).IsEqualTo(2);

        var rims = new HashSet<int>();
        for (var i = 0; i < output.Faces.Length; i++)
        {
            var entry = history.Faces[i];
            if (!IsCap(output, i))
            {
                await Assert.That(entry.Change).IsEqualTo(BrepHistoryChange.Merged);
                await Assert.That(entry.Origins.AsSpan().SequenceEqual(wallSources)).IsTrue();
                continue;
            }

            var chart = ReadCapChart(output, i);
            var original = capSources.Single(index => ReadCapChart(source, index) == chart);
            await Assert.That(entry.Change).IsEqualTo(BrepHistoryChange.Kept);
            await Assert.That(entry.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, original));
            var rim = ReadCapTrim(output, i).Edge!.Value;
            rims.Add(rim);
            var originalRim = ReadCapTrim(source, original).Edge!.Value;
            await Assert.That(history.Edges[rim].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, originalRim));
            await Assert.That(history.Edges[rim].Faces.Contains(i)).IsTrue();
        }

        await Assert.That(rims.Count).IsEqualTo(2);
        var seam = Enumerable.Range(0, output.Edges.Length).Single(index => !rims.Contains(index));
        await Assert.That(history.Edges[seam].Origins.IsEmpty).IsTrue();
    }

    private static async Task VerifyBoreHistory(BrepHistoryResult removal, BrepRecord source, BrepFaceId[] picked, int outerWall)
    {
        var output = removal.Body;
        var history = removal.History;
        history.ValidateCounts(new(output.Faces.Length, output.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var kept = Enumerable.Range(0, source.Faces.Length).Where(i => source.Faces[i].Loops.Length == 2 && !picked.Contains(new(i)))
            .Append(outerWall).ToHashSet();
        await Assert.That(kept.Count).IsEqualTo(3);
        var walls = Enumerable.Range(0, source.Faces.Length).Except(kept).Except(picked.Select(id => id.Index))
            .Select(index => BrepHistoryFaceOrigin.Face(0, index)).ToArray();
        await Assert.That(walls.Length).IsEqualTo(2);

        var keptEdges = new HashSet<int>();
        for (var i = 0; i < history.Faces.Length; i++)
        {
            var entry = history.Faces[i];
            if (entry.Change == BrepHistoryChange.Merged)
            {
                await Assert.That(entry.Origins.AsSpan().SequenceEqual(walls)).IsTrue();
                continue;
            }
            await Assert.That(entry.Change).IsEqualTo(BrepHistoryChange.Kept);
            var origin = entry.Origins.Single();
            var original = kept.Single(index => origin == BrepHistoryFaceOrigin.Face(0, index));
            kept.Remove(original);
            await Assert.That(ReadFaceChart(output, i)).IsEqualTo(ReadFaceChart(source, original));
            var from = source.Faces[original].Loops.SelectMany(id => source.Loops[id].Trims).ToArray();
            var to = output.Faces[i].Loops.SelectMany(id => output.Loops[id].Trims).ToArray();
            for (var trim = 0; trim < to.Length; trim++)
            {
                var edge = to[trim].Edge!.Value;
                keptEdges.Add(edge);
                await Assert.That(history.Edges[edge].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, from[trim].Edge!.Value));
            }
        }
        await Assert.That(kept.Count).IsEqualTo(0);
        await Assert.That(keptEdges.Count).IsEqualTo(5);
        var seam = Enumerable.Range(0, output.Edges.Length).Single(i => !keptEdges.Contains(i));
        await Assert.That(history.Edges[seam].Origins.IsEmpty).IsTrue();
    }

    private static string ReadFaceChart(BrepRecord record, int index)
    {
        var face = record.Faces[index];
        var loops = face.Loops.Select(id => record.Loops[id].Trims.Select(trim =>
        {
            var edge = record.Edges[trim.Edge!.Value];
            return new { trim.ParameterCurve, trim.ParameterInterval, trim.IsReversed, edge.Curve, edge.Start, edge.End, edge.Tolerance };
        }));
        return JsonSerializer.Serialize(new { face.Surface, face.Plane, face.ModeledDomain, face.FirstSideIsReversed, face.Tolerance, Loops = loops });
    }

    private static bool IsCap(BrepRecord record, int index) =>
        record.Faces[index].Loops is [var loop] && record.Loops[loop].Trims.Length == 1;

    private static TrimRecord ReadCapTrim(BrepRecord record, int index) =>
        record.Loops[record.Faces[index].Loops[0]].Trims[0];

    private static string ReadCapChart(BrepRecord record, int index)
    {
        var face = record.Faces[index];
        var trim = ReadCapTrim(record, index);
        var edge = record.Edges[trim.Edge!.Value];
        return JsonSerializer.Serialize(new { face.Surface, face.Plane, face.ModeledDomain, trim.ParameterCurve,
            trim.ParameterInterval, trim.IsReversed, edge.Curve, edge.Start, edge.End });
    }
}
