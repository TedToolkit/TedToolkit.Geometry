// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The isolated vertex ownership follows solidcore-record/src/brep/topology.rs and the native point archives.

using System.Buffers.Binary;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeVertexWriterTests
{
    /// <summary>Writes the isolated vertex, applies the native tolerance rules, and keeps its exact point coordinates.</summary>
    [Test]
    [Arguments(2.5e-8, 7e-8, 2.5e-8, 7e-8, false)]
    [Arguments(0d, 7e-8, 7e-8, 7e-8, true)]
    [Arguments(7e-8, 2.5e-8, 7e-8, 7e-8, true)]
    public async Task Should_write_a_fresh_isolated_vertex(double bodyZone, double vertexZone,
        double outputBodyZone, double outputVertexZone, bool preserveBoundaries)
    {
        var point = new Coordinate3(BitConverter.Int64BitsToDouble(long.MinValue), -2.5, 300000);
        var input = CreatePoint(point, bodyZone, vertexZone);
        var file = preserveBoundaries ? BrepConverter.ToSolidCoreNative(input, preserveBoundaries: true) : BrepConverter.ToSolidCoreNative(input);

        var restored = await CheckNativePoint(file, point, outputBodyZone, outputVertexZone, preserveBoundaries);
        await Assert.That(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries).Encode().SequenceEqual(file.Encode())).IsTrue();
    }

    /// <summary>Re-exports both native point archives using the current geometry schema and the reader's normalized body zone.</summary>
    [Test]
    [Arguments("round_face_datums", "TEDTOOLKIT_ROUND_FACE_DATUMS_REFERENCE", "current-wire", 5)]
    [Arguments("native_binary_brep", "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE", "point-wire", 4)]
    public async Task Should_reexport_native_point_archives(string fixture, string reference, string key, int sourceVersion)
    {
        // The version-5 archive is from the pinned tree. The earlier version-4 archive checks signed zero and file-only metadata.
        var (wire, _) = await SolidCoreReference.ReadRecord(fixture, reference, key);
        var sourceBytes = System.Convert.FromHexString(wire.GetString()!);
        var source = SolidCoreNativeBrepFile.Decode(sourceBytes);
        await Assert.That(source.Solid.GetProperty("version").GetInt32()).IsEqualTo(sourceVersion);
        var input = BrepConverter.FromSolidCoreNative(source);
        var expected = sourceVersion == 5 ? new Coordinate3(2, 3, 4) :
            new Coordinate3(BitConverter.Int64BitsToDouble(long.MinValue), -2.5, 300000);

        var output = BrepConverter.ToSolidCoreNative(input, preserveBoundaries: true);

        _ = await CheckNativePoint(output, expected, bodyZone: 5e-8, vertexZone: 5e-8, preserveBoundaries: true);
        if (sourceVersion == 5)
        {
            // The pinned archive already has the geometry writer's metadata and runtime defaults.
            NormalizeArchivedBodyBand(sourceBytes);
            await Assert.That(output.Encode().SequenceEqual(sourceBytes)).IsTrue();
        }
    }

    /// <summary>Refuses a vertex mass attribute that the native point fields cannot carry.</summary>
    [Test]
    public async Task Should_refuse_an_isolated_vertex_with_a_mass_attribute()
    {
        var point = CreatePoint(default, 1e-6, 1e-6);
        point = point with { Vertices = [point.Vertices[0] with { MassAttribute = new MassAttributeRecord(2, 0) }] };
        point.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(point)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses multiple isolated vertices even when each belongs to the exterior region.</summary>
    [Test]
    public async Task Should_refuse_two_vertex_shells()
    {
        var point = CreatePoint(default, 1e-6, 1e-6);
        var second = point.Vertices[0] with { Point = new(1, 2, 3) };
        var pair = point with
        {
            Vertices = [point.Vertices[0], second],
            Shells = [point.Shells[0], ShellRecord.FromVertex(1)],
            Regions = [new RegionRecord(true, false, [new(0, false), new(1, false)])],
        };
        pair.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(pair)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses a point whose body and vertex both lack a positive native tolerance.</summary>
    [Test]
    public async Task Should_refuse_an_isolated_vertex_with_only_zero_zones()
    {
        var point = CreatePoint(default, 0, 0);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(point)).Throws<NotSupportedException>();
    }

    private static BrepRecord CreatePoint(Coordinate3 point, double bodyZone, double vertexZone) =>
        new(BrepRecord.CurrentVersion, [new VertexRecord(point, null) { Tolerance = vertexZone }], [], [], [],
            [ShellRecord.FromVertex(0)], [new RegionRecord(true, false, [new(0, false)])]) { Tolerance = bodyZone };

    private static void NormalizeArchivedBodyBand(Span<byte> bytes)
    {
        var key = "tolerance"u8;
        const byte floatTag = 5;
        var valueStart = sizeof(uint) + key.Length + 1;
        Span<byte> field = stackalloc byte[valueStart + sizeof(double)];
        BinaryPrimitives.WriteUInt32LittleEndian(field, (uint)key.Length);
        key.CopyTo(field[sizeof(uint)..]);
        field[valueStart - 1] = floatTag;
        BinaryPrimitives.WriteInt64LittleEndian(field[valueStart..], BitConverter.DoubleToInt64Bits(1e-5));
        var start = bytes.IndexOf(field);
        if (start < 0 || bytes[(start + field.Length)..].IndexOf(field) >= 0)
            throw new InvalidOperationException("Expected exactly one archived body band to normalize.");
        BinaryPrimitives.WriteInt64LittleEndian(bytes[(start + valueStart)..], BitConverter.DoubleToInt64Bits(1e-7));
    }

    private static async Task<BrepRecord> CheckNativePoint(SolidCoreNativeBrepFile file, Coordinate3 expected,
        double bodyZone, double vertexZone, bool preserveBoundaries)
    {
        var decoded = SolidCoreNativeBrepFile.Decode(file.Encode());
        var solid = decoded.Solid;
        await Assert.That(solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        var regions = solid.GetProperty("regions");
        await Assert.That(regions.GetArrayLength()).IsEqualTo(1);
        await Assert.That(regions[0].GetProperty("void").GetBoolean()).IsFalse();
        var shellUses = regions[0].GetProperty("shells");
        await Assert.That(shellUses.GetArrayLength()).IsEqualTo(1);
        await Assert.That(shellUses[0].GetInt32()).IsEqualTo(0);
        var shells = solid.GetProperty("shells");
        await Assert.That(shells.GetArrayLength()).IsEqualTo(1);
        await Assert.That(shells[0].GetProperty("kind").GetString()).IsEqualTo("vertex");
        await Assert.That(shells[0].GetProperty("vertex").GetInt32()).IsEqualTo(0);
        await Assert.That(solid.GetProperty("faces").GetArrayLength()).IsEqualTo(0);
        await Assert.That(solid.GetProperty("edges").GetArrayLength()).IsEqualTo(0);
        var vertices = solid.GetProperty("vertices");
        await Assert.That(vertices.GetArrayLength()).IsEqualTo(1);
        var nativePoint = vertices[0].GetProperty("point");
        await CheckPoint(new(nativePoint[0].GetDouble(), nativePoint[1].GetDouble(), nativePoint[2].GetDouble()), expected);
        await Assert.That(solid.GetProperty("tolerance").GetDouble()).IsEqualTo(2 * bodyZone);
        await Assert.That(vertices[0].GetProperty("tolerance").GetDouble()).IsEqualTo(2 * vertexZone);
        foreach (var name in new[] { "color", "paint", "boundaries", "face_sources", "history" })
            await Assert.That(decoded.Metadata.GetProperty(name).ValueKind).IsEqualTo(JsonValueKind.Null);
        await Assert.That(decoded.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        await Assert.That(decoded.MeasuredSize).IsEqualTo(0);

        var restored = BrepConverter.FromSolidCoreNative(decoded);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetShell(new(0)).Vertex!.Value).IsEqualTo(new BrepVertexId(0));
        await Assert.That(body.GetShell(new(0)).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(body.GetRegion(new(0)).IsExterior).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((0, 0));
        var vertex = body.GetVertex(new(0));
        await CheckPoint(new(vertex.Point.X, vertex.Point.Y, vertex.Point.Z), expected);
        await Assert.That(body.Tolerance).IsEqualTo(bodyZone);
        await Assert.That(vertex.Tolerance).IsEqualTo(vertexZone);
        return restored;
    }

    private static async Task CheckPoint(Coordinate3 actual, Coordinate3 expected)
    {
        await Assert.That(BitConverter.DoubleToInt64Bits(actual.X)).IsEqualTo(BitConverter.DoubleToInt64Bits(expected.X));
        await Assert.That(actual.Y).IsEqualTo(expected.Y);
        await Assert.That(actual.Z).IsEqualTo(expected.Z);
    }
}
