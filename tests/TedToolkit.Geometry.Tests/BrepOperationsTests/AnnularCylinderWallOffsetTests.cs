// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the outer cylindrical wall move of SolidCore gallery #3283.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class AnnularCylinderWallOffsetTests
{
    /// <summary>Moves the outer wall while keeping the bore, cap charts and oriented edge clocks.</summary>
    [Test]
    [Arguments(2d, 22d, false)]
    [Arguments(-2d, 18d, false)]
    [Arguments(2d, 22d, true)]
    public async Task Should_move_only_the_outer_wall_of_an_annular_cylinder(double distance, double radius, bool placed)
    {
        var source = ReadTube();
        if (placed)
        {
            var placement = new Transform3d(new(31, -75, 22), new(0, 1, 0), new(0, 0, 1));
            source = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(source, validateTopology: true).Transform(placement));
        }
        var snapshot = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var held = BrepConverter.ToRecordWithRadialUses(original);

        var moved = BrepOperations.OffsetFaces(source, [new(0)], distance);
        BrepConverter.ValidateRecord(moved);
        var body = BrepConverter.ToKernel(moved, validateTopology: true);
        var findings = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(findings.IsValid).IsTrue().Because(string.Join(" | ", findings.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((moved.Faces.Length, moved.Edges.Length, moved.Vertices.Length)).IsEqualTo((4, 6, 4));
        await Assert.That(moved.Tolerance).IsEqualTo(held.Tolerance);
        await Assert.That(JsonSerializer.Serialize(moved.Shells)).IsEqualTo(JsonSerializer.Serialize(held.Shells));
        await Assert.That(JsonSerializer.Serialize(moved.Regions)).IsEqualTo(JsonSerializer.Serialize(held.Regions));

        var cylinder = (CylinderSurfaceRecord)moved.Faces[0].SurfaceLabel!;
        var previous = (CylinderSurfaceRecord)held.Faces[0].SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(radius).Within(1e-10);
        await Assert.That(cylinder.Frame).IsEqualTo(previous.Frame);
        await Assert.That(moved.Faces[0].ModeledDomain).IsEqualTo(held.Faces[0].ModeledDomain);
        await Assert.That(moved.Faces[0].Tolerance).IsEqualTo(held.Faces[0].Tolerance);
        await Assert.That(JsonSerializer.Serialize(moved.Loops[moved.Faces[0].Loops[0]]))
            .IsEqualTo(JsonSerializer.Serialize(held.Loops[held.Faces[0].Loops[0]]));

        var annulusArea = Math.PI * (radius * radius - 100);
        var volume = body.GetVolume(1e-8);
        var area = body.GetSurfaceArea(1e-8);
        await Assert.That(volume).IsEqualTo(10 * annulusArea).Within(1e-4);
        await Assert.That(area).IsEqualTo(2 * annulusArea + 20 * Math.PI * (radius + 10)).Within(1e-4);
        if (distance > 0)
        {
            // The pinned b11 report is independent of the managed geometry and stores no raw output body.
            await Assert.That(volume).IsEqualTo(12063.715789722144).Within(1e-4);
            await Assert.That(area).IsEqualTo(4423.362456248126).Within(1e-4);
        }
        for (var face = 1; face < moved.Faces.Length; face++)
        {
            var originalFace = held.Faces[face];
            await Assert.That(JsonSerializer.Serialize(moved.Faces[face])).IsEqualTo(JsonSerializer.Serialize(originalFace));
            var fixedLoop = originalFace.Loops[^1];
            await Assert.That(JsonSerializer.Serialize(moved.Loops[fixedLoop])).IsEqualTo(JsonSerializer.Serialize(held.Loops[fixedLoop]));
            if (face == 1)
                continue;
            await Assert.That(body.GetFaceArea(new(face), 1e-8)).IsEqualTo(annulusArea).Within(1e-4);
            var rimLoop = originalFace.Loops[0];
            var oldGuide = (HomogeneousSplineCurve2dRecord)held.Loops[rimLoop].Trims[0].ParameterCurve;
            var guide = (HomogeneousSplineCurve2dRecord)moved.Loops[rimLoop].Trims[0].ParameterCurve;
            await Assert.That(guide.Degree).IsEqualTo(oldGuide.Degree);
            await Assert.That(guide.Knots.SequenceEqual(oldGuide.Knots)).IsTrue();
            await Assert.That(guide.Controls.Select(point => point.Weight).SequenceEqual(oldGuide.Controls.Select(point => point.Weight))).IsTrue();
        }

        await CheckEdgeClocks(held, moved, body);
        var tracked = BrepOperations.OffsetFacesWithHistory(source, [new(0)], distance);
        tracked.History.ValidateCounts(new(4, 6), [new(4, 6)]);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(moved));
        for (var face = 0; face < moved.Faces.Length; face++)
        {
            await Assert.That(tracked.History.Faces[face].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, face));
            await Assert.That(tracked.History.Faces[face].Change).IsEqualTo(face == 0 ? BrepHistoryChange.Modified : BrepHistoryChange.Kept);
        }
        for (var edge = 0; edge < moved.Edges.Length; edge++)
            await Assert.That(tracked.History.Edges[edge].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, edge));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Refuses a move that consumes the annular material and retains the original snapshot.</summary>
    [Test]
    [Arguments(-10d)]
    [Arguments(-11d)]
    public async Task Should_refuse_an_outer_wall_that_reaches_or_crosses_the_bore(double distance)
    {
        var source = ReadTube();
        var snapshot = JsonSerializer.Serialize(source);
        await Assert.That(() => BrepOperations.OffsetFaces(source, [new(0)], distance)).Throws<InvalidOperationException>();
        await Assert.That(() => BrepOperations.OffsetFacesWithHistory(source, [new(0)], distance)).Throws<InvalidOperationException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Leaves the existing dispatch for other selected faces in the tube.</summary>
    [Test]
    public async Task Should_refuse_to_use_the_outer_wall_route_for_the_bore()
    {
        var source = ReadTube();
        await Assert.That(() => BrepOperations.OffsetFaces(source, [new(1)], 2)).Throws<NotSupportedException>();
    }

    private static async Task CheckEdgeClocks(BrepRecord source, BrepRecord moved, Brep body)
    {
        for (var id = 0; id < moved.Edges.Length; id++)
        {
            var before = source.Edges[id];
            var after = moved.Edges[id];
            await Assert.That((after.Start, after.End, after.StartVertex, after.EndVertex, after.IsRayTraversalReversed, after.Tolerance))
                .IsEqualTo((before.Start, before.End, before.StartVertex, before.EndVertex, before.IsRayTraversalReversed, before.Tolerance));
            var uses = after.Uses!.Value;
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses[0].IsUpper != uses[1].IsUpper && uses.SequenceEqual(before.Uses!.Value)).IsTrue();
            if (id >= 3)
            {
                await Assert.That(JsonSerializer.Serialize(after)).IsEqualTo(JsonSerializer.Serialize(before));
                continue;
            }
            var edge = body.GetEdge(new(id));
            foreach (var use in uses)
            {
                var face = body.GetFace(new(use.Face));
                var trim = body.GetLoopTrim(new(new(use.Face), false), face.Loops[use.LoopIndex], use.TrimIndex);
                for (var station = 0; station <= 8; station++)
                {
                    var t = station / 8d;
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(trim.IsReversed ? 1 - t : t));
                    var uv = body.EvaluateParameterTrim(trim, t);
                    var lift = face.Surface.Evaluate(uv.X, uv.Y);
                    await Assert.That(double.Hypot(double.Hypot(point.X - lift.X, point.Y - lift.Y), point.Z - lift.Z))
                        .IsLessThanOrEqualTo(1e-8);
                }
            }
        }
    }

    private static BrepRecord ReadTube()
    {
        const string name = "3283-offset-face-cylinder-wall.bodies.json.gz";
        const string hash = "288063F094CC3001A82CE105CEDF086F16150CB519EAEE8EEA558B587FE27A15";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException($"The saved native #3283 fixture '{name}' differs from the pin.");
        input.Position = 0;
        using var archive = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(archive);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b7"));
    }
}
