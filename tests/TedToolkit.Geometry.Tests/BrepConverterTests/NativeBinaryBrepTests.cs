using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeBinaryBrepTests
{
    private const string Fixture = "native_binary_brep";
    private const string Reference = "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE";

    [Test]
    public async Task Should_exchange_exact_numeric_tags_and_utf8_strings_with_rust()
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "tagged-json");
        var wire = await ReadBytes("tagged");

        var decoded = SolidCoreTaggedBinary.Decode(wire);
        var fromJson = SolidCoreTaggedBinary.Encode(source);
        var reencoded = SolidCoreTaggedBinary.Encode(decoded);

        await Assert.That(wire.Length).IsEqualTo((int)native["tagged"][0]);
        await Assert.That(fromJson.SequenceEqual(wire)).IsTrue();
        await Assert.That(reencoded.SequenceEqual(wire)).IsTrue();
        await Assert.That(decoded[3].GetInt64()).IsEqualTo(long.MinValue);
        await Assert.That(decoded[4].GetUInt64()).IsEqualTo(ulong.MaxValue);
        await Assert.That(BitConverter.DoubleToInt64Bits(decoded[7].GetDouble())).IsEqualTo(long.MinValue);
        await Assert.That(decoded[9].GetDouble()).IsEqualTo(double.MaxValue);
        await Assert.That(BitConverter.DoubleToInt64Bits(decoded[10].GetDouble())).IsEqualTo(1);
        await Assert.That(decoded[11].GetString()).IsEqualTo("路径𐐷");
        await Assert.That(decoded[12].GetProperty("text").GetString()).IsEqualTo("quote: \" and NUL: \0");
    }

    [Test]
    [Arguments("point")]
    [Arguments("box")]
    [Arguments("cylinder")]
    public async Task Should_round_trip_native_files_without_altering_wire_geometry(string name)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-wire");
        var wire = System.Convert.FromHexString(raw.GetString()!);
        var native = observations[name];

        var file = SolidCoreNativeBrepFile.Decode(wire);

        await Assert.That(wire.Length).IsEqualTo((int)native[0]);
        await Assert.That(file.Solid.GetProperty("faces").GetArrayLength()).IsEqualTo((int)native[1]);
        await Assert.That(file.Solid.GetProperty("edges").GetArrayLength()).IsEqualTo((int)native[2]);
        await Assert.That(file.Solid.GetProperty("vertices").GetArrayLength()).IsEqualTo((int)native[3]);
        await Assert.That(file.MeasuredSize).IsEqualTo(native[4]);
        await Assert.That(file.Encode().SequenceEqual(wire)).IsTrue();
        var record = BrepConverter.FromSolidCoreNative(file);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        if (name == "point")
        {
            var point = file.Solid.GetProperty("vertices")[0].GetProperty("point");
            await Assert.That(BitConverter.DoubleToInt64Bits(point[0].GetDouble())).IsEqualTo(long.MinValue);
            var boundary = file.Metadata.GetProperty("boundaries")[0][0];
            await Assert.That(BitConverter.DoubleToInt64Bits(boundary[1].GetDouble())).IsEqualTo(1);
            var runtime = file.Payload.GetProperty("runtime").GetProperty("coarse_missing");
            await Assert.That(runtime[1].GetUInt64()).IsEqualTo(ulong.MaxValue);
            await Assert.That(body.GetShell(new(0)).Vertex).IsEqualTo(new BrepVertexId(0));
            await Assert.That(BitConverter.DoubleToInt64Bits(body.GetVertex(new(0)).Point.X)).IsEqualTo(long.MinValue);
        }
        else
        {
            await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(native[5]).Within(1e-8);
        }
    }

    [Test]
    public async Task Should_write_a_modified_file_in_the_native_format()
    {
        var original = SolidCoreNativeBrepFile.Decode(await ReadBytes("point"));
        var payload = JsonNode.Parse(original.Payload.GetRawText())!;
        payload["runtime"]!["size"] = JsonNode.Parse("7.0");
        var resized = SolidCoreNativeBrepFile.FromPayload(JsonSerializer.SerializeToElement(payload));
        var expected = await ReadBytes("point-resized");

        var encoded = resized.Encode();

        await Assert.That(encoded.SequenceEqual(expected)).IsTrue();
        await Assert.That(SolidCoreNativeBrepFile.Decode(encoded).MeasuredSize).IsEqualTo(7d);
        await Assert.That(original.MeasuredSize).IsEqualTo(2.5);
    }

    [Test]
    [Arguments("version", 0)]
    [Arguments("truncated", 1)]
    [Arguments("trailing", 2)]
    [Arguments("runtime", 3)]
    [Arguments("metadata", 4)]
    [Arguments("history", 5)]
    [Arguments("unknown", 6)]
    [Arguments("large-float", 8)]
    public async Task Should_agree_with_native_file_refusals(string name, int index)
    {
        var (value, rows) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-wire");
        var wire = System.Convert.FromHexString(value.GetString()!);

        await Assert.That(rows["invalid"][index]).IsEqualTo(1d);
        await Assert.That(() => SolidCoreNativeBrepFile.Decode(wire)).Throws<InvalidDataException>();
    }

    [Test]
    public async Task Should_check_collection_strings_and_nesting_before_materializing_values()
    {
        byte[] repeated = [8, 2, 0, 0, 0, 1, 0, 0, 0, (byte)'a', 0, 1, 0, 0, 0, (byte)'a', 0];
        byte[] invalidUtf8 = [6, 1, 0, 0, 0, 0xff];
        byte[] oversized = [7, 255, 255, 255, 255];
        byte[] nested = [.. Enumerable.Range(0, 49).SelectMany(_ => new byte[] { 7, 1, 0, 0, 0 }), 0];
        using var duplicate = JsonDocument.Parse("""{"a":0,"a":1}""");

        await Assert.That(() => SolidCoreTaggedBinary.Decode(repeated)).Throws<InvalidDataException>();
        await Assert.That(() => SolidCoreTaggedBinary.Decode(invalidUtf8)).Throws<InvalidDataException>();
        await Assert.That(() => SolidCoreTaggedBinary.Decode(oversized)).Throws<InvalidDataException>();
        await Assert.That(() => SolidCoreTaggedBinary.Decode(nested)).Throws<InvalidDataException>();
        await Assert.That(() => SolidCoreTaggedBinary.Encode(duplicate.RootElement)).Throws<ArgumentException>();
    }

    private static async Task<byte[]> ReadBytes(string name)
    {
        var (value, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-wire");
        return System.Convert.FromHexString(value.GetString()!);
    }
}
