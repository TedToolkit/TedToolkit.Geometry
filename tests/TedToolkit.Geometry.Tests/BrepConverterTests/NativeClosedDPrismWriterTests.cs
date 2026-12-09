// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the unrounded D-prism input in two native gallery captures.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedDPrismWriterTests
{
    [Test]
    [Arguments(false, 15d)]
    [Arguments(true, 10d)]
    public async Task Should_write_the_archived_half_disk_solid_with_its_diameter_face(bool nonUnitLine, double height)
    {
        var raw = ReadArchivedPrism(nonUnitLine);
        var source = BrepConverter.FromSolidCoreRecord(raw);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries: true).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var rebuilt = BrepConverter.FromSolidCoreNative(file);
        rebuilt.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(rebuilt, preserveBoundaries: true).Encode())).IsTrue();

        foreach (var field in new[] { "regions", "shells", "vertices" })
            await Assert.That(JsonElement.DeepEquals(raw.GetProperty(field), file.Solid.GetProperty(field))).IsTrue().Because(field);
        foreach (var (input, output) in raw.GetProperty("faces").EnumerateArray().Zip(file.Solid.GetProperty("faces").EnumerateArray()))
        {
            foreach (var field in new[] { "surface", "domain", "loops" })
                await Assert.That(JsonElement.DeepEquals(input.GetProperty(field), output.GetProperty(field))).IsTrue().Because(field);
            if (input.TryGetProperty("nurbs", out var form))
                foreach (var axis in new[] { "u_knots", "v_knots" })
                    await Assert.That(JsonElement.DeepEquals(form.GetProperty(axis), output.GetProperty("nurbs").GetProperty(axis)))
                        .IsTrue().Because(axis);
        }
        foreach (var (input, output) in raw.GetProperty("edges").EnumerateArray().Zip(file.Solid.GetProperty("edges").EnumerateArray()))
            foreach (var field in new[] { "curve", "interval", "vertices", "uses" })
                await Assert.That(JsonElement.DeepEquals(input.GetProperty(field), output.GetProperty(field))).IsTrue().Because(field);
        if (nonUnitLine)
        {
            var line = rebuilt.Edges[0];
            await Assert.That((line.Start, line.End)).IsEqualTo((0d, 10d));
            await Assert.That(line.NativeCarrier is { Kind: NativeEdgeCarrierKind.BareLine, BareLineBasis: not null }).IsTrue();
            await Assert.That(line.NativeCarrier).IsEqualTo(source.Edges[0].NativeCarrier);
        }

        var wall = rebuilt.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord);
        await Assert.That(wall.SurfaceLabel is CylinderSurfaceRecord { Radius: 10 }).IsTrue();
        await Assert.That(wall.ModeledDomain).IsEqualTo(new FaceDomainRecord(0, 0, 10 * Math.PI, height));
        await Assert.That(rebuilt.Edges.Count(edge => edge.CurveLabel is CircleRecord { Radius: 10 })).IsEqualTo(2);
        await Assert.That(rebuilt.Faces.Select(face => rebuilt.Loops[face.Loops.Single()].Trims.Length).Order()
            .SequenceEqual(new[] { 2, 2, 4, 4 })).IsTrue();
        var body = BrepConverter.ToKernel(rebuilt, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 6, 4));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        var shellSides = body.Shells.ToArray().Select(shell => shell.Faces.ToArray()).ToArray();
        await Assert.That(shellSides.Length).IsEqualTo(2);
        await Assert.That((shellSides[0].Length, shellSides[1].Length)).IsEqualTo((4, 4));
        await Assert.That(shellSides[0].All(side => shellSides[1].Count(other =>
            other.Face == side.Face && other.IsReversed != side.IsReversed) == 1)).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(50 * Math.PI * height).Within(1e-7);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(100 * Math.PI + (10 * Math.PI + 20) * height).Within(1e-7);
        await Assert.That(body.ClassifyPoint(new(0, 4, height / 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(0, -4, height / 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(body.ClassifyPoint(new(0, 12, height / 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        var (uses, samples, gap) = ReadHeldTrimLifts(body);
        await Assert.That((uses, samples)).IsEqualTo((12, 204));
        await Assert.That(gap).IsLessThanOrEqualTo(1e-9);
    }

    [Test]
    public async Task Should_require_authored_non_unit_line_basis_and_keep_the_full_cylinder_route()
    {
        var stock = BrepConverter.FromSolidCoreRecord(ReadArchivedPrism(nonUnitLine: true));
        var first = stock.Edges[0];
        await Assert.That(first.NativeCarrier is { Kind: NativeEdgeCarrierKind.BareLine, BareLineBasis: not null }).IsTrue();
        var noBasis = stock with { Edges = stock.Edges.SetItem(0, first with { NativeCarrier = null }) };
        noBasis.ValidateTopology(requireMatchingTrimParameters: true);
        var unchanged = BrepConverter.ToKernel(noBasis, validateTopology: true);
        await Assert.That(unchanged.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(unchanged.GetVolume(1e-7)).IsEqualTo(500 * Math.PI).Within(1e-7);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(noBasis)).Throws<NotSupportedException>();

        var cylinder = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 15));
        var bytes = BrepConverter.ToSolidCoreNative(cylinder).Encode();
        var read = BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.Decode(bytes));
        var body = BrepConverter.ToKernel(read, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(read).Encode())).IsTrue();
    }

    private static (int Uses, int Samples, double Gap) ReadHeldTrimLifts(Brep body)
    {
        var uses = 0;
        var samples = 0;
        var maximum = 0d;
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var id = new BrepEdgeId(index);
            var edge = body.GetEdge(id);
            var owners = body.GetRadialEdgeUses(id);
            if (owners is not [var first, var second] || first.Face == second.Face || first.IsUpper == second.IsUpper)
                return (uses, samples, double.PositiveInfinity);
            foreach (var owner in owners)
            {
                uses++;
                var face = body.GetFace(owner.Face);
                var trim = body.GetLoopTrim(new(owner.Face, false), face.Loops[owner.LoopIndex], owner.TrimIndex);
                for (var step = 0; step <= 16; step++)
                {
                    var parameter = edge.Interval.Evaluate(step / 16d);
                    var side = step == 16 ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var uv = trim.ParameterCurve.Evaluate(parameter, side);
                    var point = edge.Curve.Evaluate(parameter, side);
                    var lift = face.Plane is { } plane ? plane.Evaluate(uv.X, uv.Y) : face.Surface.Evaluate(uv.X, uv.Y);
                    maximum = Math.Max(maximum, double.Hypot(double.Hypot(lift.X - point.X, lift.Y - point.Y), lift.Z - point.Z));
                    samples++;
                }
            }
        }
        return (uses, samples, maximum);
    }

    private static JsonElement ReadArchivedPrism(bool nonUnitLine)
    {
        var (name, hash) = nonUnitLine
            ? ("cov-fillet-g2-corner-beside-a-cylinder.bodies.json.gz", "F6A463D6471EAC369CCE93E80A03627962A73DDC9F0B7A2BA74680D468F84A80")
            : ("485-fillet-d-prism-top-outline-arc-and-flat.bodies.json.gz", "3CC8D798B75C1CEAD1D1EF78894E80EDA22FF33565714FB5DF5E68802E22EB63");
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The saved D-prism archive differs from the pin.");
        input.Position = 0;
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return document.RootElement.GetProperty("b2").Clone();
    }
}
