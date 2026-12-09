// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the saved native annular cylinder in SolidCore kernel gallery case #4547.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeCappedAnnularCylinderWriterTests
{
    private const string Archive = "4547-join-revolved-rings-touching-along-a-circle.bodies.json.gz";
    private const string ArchiveHash = "00DF907FF31E59C0CB4B3CD4881F9986B2E1E4786647120A6FA4A0838F7D9CE7";

    /// <summary>Preserves the two cap loops and their distinct held clocks and radial positions.</summary>
    [Test]
    public async Task Should_preserve_the_two_annular_caps_in_the_saved_through_bore()
    {
        var raw = await ReadArchivedCylinder();
        var source = BrepConverter.FromSolidCoreRecord(raw);
        if (!Frame3d.TryCreate(new(0, 0, 18), new(1, 0, 0), new(0, -1, 0), out var frame))
            throw new InvalidOperationException("The archived frame is invalid.");

        var file = await CheckRoundTrip(source, frame, 28, 20.5, 14, chartRoundoff: 5e-14);
        foreach (var field in new[] { "regions", "shells", "vertices" })
            await Assert.That(JsonElement.DeepEquals(raw.GetProperty(field), file.Solid.GetProperty(field))).IsTrue().Because(field);
        foreach (var (archived, written) in raw.GetProperty("faces").EnumerateArray().Zip(file.Solid.GetProperty("faces").EnumerateArray()))
        foreach (var field in new[] { "surface", "domain", "loops" })
            await Assert.That(JsonElement.DeepEquals(archived.GetProperty(field), written.GetProperty(field))).IsTrue().Because(field);
        foreach (var (archived, written) in raw.GetProperty("edges").EnumerateArray().Zip(file.Solid.GetProperty("edges").EnumerateArray()))
        foreach (var field in new[] { "interval", "vertices", "uses" })
            await Assert.That(JsonElement.DeepEquals(archived.GetProperty(field), written.GetProperty(field))).IsTrue().Because(field);

        var walls = file.Solid.GetProperty("faces");
        var edges = file.Solid.GetProperty("edges");
        var archivedInnerClock = raw.GetProperty("faces")[1].GetProperty("nurbs").GetProperty("v_knots");
        var innerClock = walls[1].GetProperty("nurbs").GetProperty("v_knots");
        await Assert.That(JsonElement.DeepEquals(archivedInnerClock, innerClock)).IsTrue();
        await Assert.That(innerClock[7].GetDouble()).IsEqualTo(96.60397409788618);
        var innerWallKnot = innerClock[3].GetDouble();
        var bottomInnerPcurveKnot = walls[2].GetProperty("loops")[1].GetProperty("edges")[0]
            .GetProperty("pcurve").GetProperty("knots")[3].GetDouble();
        var topOuterPcurveKnot = walls[3].GetProperty("loops")[0].GetProperty("edges")[0]
            .GetProperty("pcurve").GetProperty("knots")[3].GetDouble();
        await Assert.That(bottomInnerPcurveKnot).IsEqualTo(Math.BitDecrement(innerWallKnot));
        await Assert.That(topOuterPcurveKnot).IsEqualTo(Math.BitIncrement(edges[1].GetProperty("nurbs").GetProperty("knots")[3].GetDouble()));
    }

    /// <summary>Writes an ordinary hollow cylinder whose two cap charts are authored as affine splines.</summary>
    [Test]
    public async Task Should_write_the_managed_hollow_cylinder_with_its_bore_open_at_both_ends()
    {
        var frame = Frame3d.Identity;
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylindricalBox(frame, 4, 1.5, 3.5, 0, 360));
        await Assert.That(source.Faces.Count(face => face is { Plane: null, Surface: { DegreeU: 1, DegreeV: 1 }, Loops.Length: 2 }))
            .IsEqualTo(2);

        var file = await CheckRoundTrip(source, frame, 3.5, 1.5, 4, chartRoundoff: 5e-14);
        await Assert.That(file.Solid.GetProperty("edges").EnumerateArray().Count(edge =>
            edge.GetProperty("curve").GetProperty("kind").GetString() == "line" &&
            edge.GetProperty("interval")[0].GetDouble() == 0 && edge.GetProperty("interval")[1].GetDouble() == 1))
            .IsEqualTo(2);
    }

    /// <summary>Rejects a shifted bore label and a cap pcurve displaced within the ordinary modeling tolerance.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_incompatible_bore_or_inner_cap_trim(bool shiftedTrim)
    {
        var original = BrepConverter.FromSolidCoreRecord(await ReadArchivedCylinder());
        BrepRecord modified;
        if (shiftedTrim)
        {
            var cap = original.Faces.First(face => face is { Plane: not null, Loops.Length: 2 });
            var loopId = cap.Loops[1];
            var loop = original.Loops[loopId];
            var trim = loop.Trims[0];
            var pcurve = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
            var shifted = pcurve with
            {
                Controls = [.. pcurve.Controls.Select(control => control with
                {
                    Numerator = control.Numerator with { X = control.Numerator.X + 5e-9 * control.Weight },
                })],
            };
            modified = original with { Loops = original.Loops.SetItem(loopId, loop with { Trims = [trim with { ParameterCurve = shifted }] }) };
        }
        else
        {
            modified = original with
            {
                Faces = [.. original.Faces.Select(face => face.SurfaceLabel is CylinderSurfaceRecord { Radius: 20.5 } cylinder
                    ? face with { SurfaceLabel = cylinder with { Frame = cylinder.Frame with { Origin = cylinder.Frame.Origin with { X = .25 } } } }
                    : face)],
            };
        }
        modified.ValidateTopology(requireMatchingTrimParameters: true);
        var before = JsonSerializer.Serialize(modified);
        await Assert.That(BrepConverter.ToKernel(modified, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        await Assert.That(() => BrepConverter.ToSolidCoreNative(modified)).Throws<NotSupportedException>();

        await Assert.That(JsonSerializer.Serialize(modified)).IsEqualTo(before);
    }

    /// <summary>Keeps the ordinary capped-cylinder route and refuses a sector outside the certified quarter- and half-turn charts.</summary>
    [Test]
    public async Task Should_keep_single_rim_cylinders_and_refuse_an_uncertified_sector_angle()
    {
        var cylinder = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3));
        var sector = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1.5, 3.5, 0, 60));
        var bytes = BrepConverter.ToSolidCoreNative(cylinder).Encode();
        var readback = BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.Decode(bytes));

        await Assert.That(readback.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(1);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(readback).Encode())).IsTrue();
        await Assert.That(BrepConverter.ToKernel(sector, validateTopology: true).IsManifoldSolid).IsTrue();
        await Assert.That(() => BrepConverter.ToSolidCoreNative(sector)).Throws<NotSupportedException>();
    }

    private static async Task<SolidCoreNativeBrepFile> CheckRoundTrip(BrepRecord source, Frame3d frame, double outer,
        double inner, double height, double chartRoundoff)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries: true).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var restored = BrepConverter.FromSolidCoreNative(file);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        var volume = Math.PI * (outer * outer - inner * inner) * height;
        var area = 2 * Math.PI * ((outer + inner) * height + outer * outer - inner * inner);
        var bore = body.ClassifyPoint(frame.ToWorld(new Point3d(0, 0, height / 2)), includeBoundary: false).Region;
        var wall = body.ClassifyPoint(frame.ToWorld(new Point3d((outer + inner) / 2, 0, height / 2)), includeBoundary: false).Region;
        var outside = body.ClassifyPoint(frame.ToWorld(new Point3d(outer * 2, 0, height / 2)), includeBoundary: false).Region;
        var radii = restored.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Select(label => label.Radius).Order();
        var rims = restored.Edges.Select(edge => edge.CurveLabel).OfType<CircleRecord>().Select(label => label.Radius).Order();

        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 6, 4));
        await Assert.That((body.Shells.Length, body.Regions.Length)).IsEqualTo((2, 2));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(volume).Within(2e-6);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(area).Within(2e-6);
        await Assert.That(bore).IsEqualTo((BrepRegionId?)new BrepRegionId(0));
        await Assert.That(wall).IsEqualTo((BrepRegionId?)new BrepRegionId(1));
        await Assert.That(outside).IsEqualTo((BrepRegionId?)new BrepRegionId(0));
        await Assert.That(radii.SequenceEqual(new[] { inner, outer })).IsTrue();
        await Assert.That(rims.SequenceEqual(new[] { inner, inner, outer, outer })).IsTrue();
        await Assert.That(restored.Faces.Count(face => face is { Plane: not null, Loops.Length: 2 })).IsEqualTo(2);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries: true).Encode())).IsTrue();

        var sampleCount = 0;
        var maximumGap = 0d;
        for (var index = 0; index < restored.Edges.Length; index++)
        {
            var edgeId = new BrepEdgeId(index);
            var edge = body.GetEdge(edgeId);
            var uses = body.GetRadialEdgeUses(edgeId).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
                for (var step = 0; step <= 16; step++)
                {
                    var fraction = step / 16d;
                    var uv = body.EvaluateParameterTrim(trim with { IsReversed = false }, fraction);
                    Point3d lifted;
                    if (face.Plane is { } plane)
                        lifted = plane.Evaluate(uv.X, uv.Y);
                    else
                    {
                        var u = Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End);
                        var v = Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End);
                        await Assert.That(Math.Max(Math.Abs(u - uv.X), Math.Abs(v - uv.Y))).IsLessThanOrEqualTo(chartRoundoff);
                        lifted = face.Surface.Evaluate(u, v);
                    }
                    maximumGap = Math.Max(maximumGap, lifted.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(fraction))).Length);
                    sampleCount++;
                }
            }
        }
        await Assert.That(sampleCount).IsEqualTo(204);
        await Assert.That(maximumGap).IsLessThanOrEqualTo(1e-10);
        return file;
    }

    private static async Task<JsonElement> ReadArchivedCylinder()
    {
        using var stream = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", Archive));
        var hash = System.Convert.ToHexString(await SHA256.HashDataAsync(stream));
        await Assert.That(hash).IsEqualTo(ArchiveHash);
        stream.Position = 0;
        using var archive = new GZipStream(stream, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(archive);
        return document.RootElement.GetProperty("b3").Clone();
    }
}
