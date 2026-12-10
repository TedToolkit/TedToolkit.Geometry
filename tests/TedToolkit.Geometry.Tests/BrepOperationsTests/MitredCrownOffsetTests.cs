// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class MitredCrownOffsetTests
{
    private const string Archive = "4492-offset-top-face-of-block-with-rounded-top-edges.bodies.json.gz";
    private const string ArchiveSha = "6AE2BA942693AD03E58EE576FB3012F8EAD691AD5A8C8802B60416EEBBA35F56";
    private const int Crown = 9;
    private const int Base = 5;
    private const double Rise = 19;

    /// <summary>Verifies that moving the top face moves all four mitred rounds and extends the walls on their held clocks.</summary>
    [Test]
    public async Task Should_move_the_mitred_crown_when_the_top_face_is_offset_outward()
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var old = BrepConverter.ToRecordWithRadialUses(stock);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.Faces.ToArray().Count(face => face.SurfaceLabel is CylinderFaceLabel cylinder && Near(cylinder.Radius, 3))).IsEqualTo(4);

        var portable = BrepOperations.OffsetFaces(source, [new BrepFaceId(Crown)], Rise);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        var result = BrepConverter.ToRecordWithRadialUses(body);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 20, 12));

        var volume = body.GetVolume(1e-8);
        var area = body.GetSurfaceArea(1e-7);
        await Assert.That(volume).IsEqualTo(34539.95568274696).Within(2e-4);
        await Assert.That(area).IsEqualTo(6274.63712173157).Within(2e-4);
        await Assert.That(volume - stock.GetVolume(1e-8)).IsEqualTo(40 * 30 * Rise).Within(2e-4);
        await Assert.That(area - stock.GetSurfaceArea(1e-7)).IsEqualTo(2 * (40 + 30) * Rise).Within(2e-4);

        await Assert.That(JsonSerializer.Serialize(result.Loops)).IsEqualTo(JsonSerializer.Serialize(old.Loops));
        await Assert.That(JsonSerializer.Serialize(result.Faces[Base])).IsEqualTo(JsonSerializer.Serialize(old.Faces[Base]));
        await Assert.That(JsonSerializer.Serialize(result.Shells)).IsEqualTo(JsonSerializer.Serialize(old.Shells));
        await Assert.That(JsonSerializer.Serialize(result.Regions)).IsEqualTo(JsonSerializer.Serialize(old.Regions));
        await Assert.That(result.Faces.Select(face => (face.ModeledDomain, face.FirstSideIsReversed, face.Tolerance))
            .SequenceEqual(old.Faces.Select(face => (face.ModeledDomain, face.FirstSideIsReversed, face.Tolerance)))).IsTrue();
        await Assert.That(result.Tolerance).IsEqualTo(old.Tolerance);
        await Assert.That(result.Vertices.Select(vertex => vertex.Tolerance)
            .SequenceEqual(old.Vertices.Select(vertex => vertex.Tolerance))).IsTrue();
        for (var i = 0; i < old.Edges.Length; i++)
        {
            var a = old.Edges[i];
            var b = result.Edges[i];
            await Assert.That((b.Start, b.End, b.StartVertex, b.EndVertex, b.Tolerance))
                .IsEqualTo((a.Start, a.End, a.StartVertex, a.EndVertex, a.Tolerance));
            await Assert.That(b.Uses.GetValueOrDefault().SequenceEqual(a.Uses.GetValueOrDefault())).IsTrue();
            await Assert.That(HasExpectedStations(stock, body, new(i))).IsTrue();
        }

        await Assert.That(body.GetFace(new(Crown)).Surface.ControlPoints.ToArray().All(point => Near(point.Z, 29))).IsTrue();
        var movedRounds = body.Faces.ToArray().Count(face => face.SurfaceLabel is CylinderFaceLabel cylinder &&
            Near(cylinder.Radius, 3) && Near(cylinder.Frame.Origin.Z, 26));
        await Assert.That(movedRounds).IsEqualTo(4);
        await Assert.That(InRegion(body, new(20, 15, 20), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(.2, 15, 25.5), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(.2, 15, 28.5), exterior: true)).IsTrue();
        await Assert.That(InRegion(body, new(1.75, 15, 28.5), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(20, 15, 29.1), exterior: true)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Replays the pinned inward crown move while all four original planar walls remain.</summary>
    [Test]
    [Arguments(-6d)]
    [Arguments(-6.9)]
    public async Task Should_move_the_mitred_crown_inward_without_consuming_the_walls(double distance)
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var original = BrepConverter.ToRecordWithRadialUses(stock);

        var moved = BrepOperations.OffsetFaces(source, [new BrepFaceId(Crown)], distance);
        moved.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(moved, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 20, 12));
        await Assert.That(body.GetFace(new(Crown)).Surface.ControlPoints.ToArray().All(point => Near(point.Z, 10 + distance))).IsTrue();
        await Assert.That(body.Faces.ToArray().Count(face => face.SurfaceLabel is CylinderFaceLabel cylinder &&
            Near(cylinder.Radius, 3) && Near(cylinder.Frame.Origin.Z, 7 + distance))).IsEqualTo(4);

        // Native #1060 uses the box volume less the round cross sections and the four mitred overlaps.
        var loss = 9 * (1 - Math.PI / 4);
        var expectedVolume = 1200 * (10 + distance) - 140 * loss + 4 * (6 * loss - 9);
        var volume = body.GetVolume(1e-8);
        await Assert.That(volume).IsEqualTo(expectedVolume).Within(1e-7 * expectedVolume);
        await Assert.That(volume - stock.GetVolume(1e-8)).IsEqualTo(40 * 30 * distance).Within(2e-4);
        await Assert.That(JsonSerializer.Serialize(moved.Loops)).IsEqualTo(JsonSerializer.Serialize(original.Loops));
        await Assert.That(JsonSerializer.Serialize(moved.Faces[Base])).IsEqualTo(JsonSerializer.Serialize(original.Faces[Base]));
        await Assert.That(moved.Edges.Select(edge => (edge.Start, edge.End, edge.StartVertex, edge.EndVertex, edge.Tolerance))
            .SequenceEqual(original.Edges.Select(edge => (edge.Start, edge.End, edge.StartVertex, edge.EndVertex, edge.Tolerance)))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies the native #2020 tangent transition on the ordinary face-offset path.</summary>
    [Test]
    public async Task Should_consume_the_four_straight_walls_when_the_mitred_crown_reaches_the_base()
    {
        const double distance = -7;
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);

        var portable = BrepOperations.OffsetFaces(source, [new BrepFaceId(Crown)], distance);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.Tolerance).IsEqualTo(stock.Tolerance);

        var stationary = body.Faces.ToArray().Single(face => face.Plane is not null &&
            face.NurbsForm.ControlPoints.ToArray().All(point => point.Z == 0));
        var oldBase = stock.GetFace(new(Base));
        await Assert.That(stationary.ModeledDomain).IsEqualTo(oldBase.ModeledDomain);
        await Assert.That(stationary.NurbsForm.ControlPoints.SequenceEqual(oldBase.NurbsForm.ControlPoints)).IsTrue();
        var heldRadii = stock.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>()
            .Select(cylinder => cylinder.Radius).Order().ToArray();
        var movedRounds = body.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>().ToArray();
        await Assert.That(movedRounds.Length).IsEqualTo(4);
        await Assert.That(movedRounds.All(cylinder => Near(cylinder.Radius, 3) && Near(cylinder.Frame.Origin.Z, 0))).IsTrue();
        await Assert.That(movedRounds.Select(cylinder => cylinder.Radius).Order().SequenceEqual(heldRadii)).IsTrue();

        // The stationary footprint meets all four full quarter rounds at their tangent rails.
        Point3d[] corners = [new(0, 0, 0), new(40, 0, 0), new(40, 30, 0), new(0, 30, 0),
            new(3, 3, 3), new(37, 3, 3), new(37, 27, 3), new(3, 27, 3)];
        foreach (var corner in corners)
            await Assert.That(body.Vertices.ToArray().Any(vertex => vertex.Point.OffsetFrom(corner).Length < 1e-7)).IsTrue();
        var oldCrownEdges = stock.Edges.ToArray().Where(edge =>
            stock.GetVertex(edge.StartVertex!.Value).Point.Z > 0 && stock.GetVertex(edge.EndVertex!.Value).Point.Z > 0).ToArray();
        await Assert.That(oldCrownEdges.Length).IsEqualTo(12);
        foreach (var original in oldCrownEdges)
            await Assert.That(body.Edges.ToArray().Count(edge => FollowsTranslatedClock(original, edge))).IsEqualTo(1);

        var quarterLoss = 9 * (1 - Math.PI / 4);
        var expectedVolume = 1200 * 3 - 140 * quarterLoss + 4 * (6 * quarterLoss - 9);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-6 * expectedVolume);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);

        static bool FollowsTranslatedClock(BrepEdge original, BrepEdge moved)
        {
            if (original.Interval != moved.Interval || original.Tolerance != moved.Tolerance)
                return false;
            ReadOnlySpan<double> fractions = [0, .23, .76, 1];
            foreach (var fraction in fractions)
            {
                var t = original.Interval.Evaluate(fraction);
                if (moved.Curve.Evaluate(t).OffsetFrom(original.Curve.Evaluate(t).Along(new(0, 0, 1), distance)).Length >= 1e-7)
                    return false;
            }
            return true;
        }
    }

    /// <summary>Verifies that the retained-wall construction refuses once the tangent station reaches the base.</summary>
    [Test]
    public async Task Should_exclude_the_consumed_wall_transition_from_the_retained_crown_constructor()
    {
        var source = await ReadStock();
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var constructor = typeof(Brep).GetMethod("TryOffsetMitredCrown",
            System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)
            ?? throw new InvalidOperationException("The retained crown constructor is unavailable.");
        // Exercise the specialized constructor so a future topology-changing public route can admit this native case.
        await Assert.That(constructor.Invoke(body, [new BrepFaceId(Crown), -7d, body.Tolerance, CancellationToken.None])).IsNull();
        await Assert.That(constructor.Invoke(body, [new BrepFaceId(Crown), -7.5d, body.Tolerance, CancellationToken.None])).IsNull();
    }

    /// <summary>Verifies that a tracked crown move reports each original entity and marks the selected top face modified.</summary>
    [Test]
    public async Task Should_report_the_original_face_and_edge_ids_when_the_mitred_crown_moves()
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        BrepFaceId[] selected = [new(Crown)];
        var ordinary = BrepOperations.OffsetFaces(source, selected, Rise);
        var tracked = BrepOperations.OffsetFacesWithHistory(source, selected, Rise);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));

        var history = tracked.History;
        history.ValidateCounts(new(tracked.Body.Faces.Length, tracked.Body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        await Assert.That(history.Faces.Length).IsEqualTo(source.Faces.Length);
        await Assert.That(history.Edges.Length).IsEqualTo(source.Edges.Length);
        for (var i = 0; i < history.Faces.Length; i++)
        {
            var face = history.Faces[i];
            await Assert.That(face.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, i));
            await Assert.That(face.Change).IsEqualTo(i == Crown ? BrepHistoryChange.Modified : BrepHistoryChange.Kept);
        }

        for (var i = 0; i < history.Edges.Length; i++)
        {
            var edge = history.Edges[i];
            await Assert.That(edge.Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, i));
            var owners = source.Edges[i].Uses.GetValueOrDefault().Select(use => use.Face).Distinct().Order();
            await Assert.That(edge.Faces.SequenceEqual(owners)).IsTrue();
        }

        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private static async Task<BrepRecord> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", Archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(ArchiveSha);
        using var compressed = new MemoryStream(bytes);
        using var stream = new GZipStream(compressed, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(stream);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b12"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }

    private static bool HasExpectedStations(Brep stock, Brep result, BrepEdgeId id)
    {
        var old = stock.GetEdge(id);
        var revision = result.GetEdge(id);
        var fromBase = stock.GetVertex(old.StartVertex!.Value).Point.Z == 0;
        var toBase = stock.GetVertex(old.EndVertex!.Value).Point.Z == 0;
        ReadOnlySpan<double> fractions = [0, .17, .43, .82, 1];
        foreach (var fraction in fractions)
        {
            var t = old.Interval.Evaluate(fraction);
            var p = old.Curve.Evaluate(t);
            var q = revision.Curve.Evaluate(t);
            var expectedZ = fromBase == toBase ? p.Z + (fromBase ? 0 : Rise) : p.Z * (26d / 7);
            if (!Near(q.X, p.X) || !Near(q.Y, p.Y) || !Near(q.Z, expectedZ))
                return false;
        }
        return true;
    }

    private static bool InRegion(Brep body, Point3d point, bool exterior) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        body.GetRegion(id).IsExterior == exterior && (exterior || !body.GetRegion(id).IsVoid);

    private static bool Near(double a, double b) => Math.Abs(a - b) <= 1e-7;
}
