// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/native/binary.rs.

using System.Buffers;
using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using System.Text.Encodings.Web;
using System.Text.Json;

namespace TedToolkit.Geometry.Record;

/// <summary>Encodes the ordered JSON-shaped values in SolidCore's tagged binary format.</summary>
public static class SolidCoreTaggedBinary
{
    internal const int MaximumBytes = 256 << 20;
    internal const int MaximumCollectionItems = 1_000_000;
    private const int MaximumValues = 20_000_000;
    private const int MaximumStringBytes = 1 << 20;
    private const int MaximumDepth = 48;
    private static readonly UTF8Encoding Utf8 = new(encoderShouldEmitUTF8Identifier: false, throwOnInvalidBytes: true);

    /// <summary>Encodes one value with little-endian numeric tags and UTF-8 names and strings.</summary>
    /// <param name="value">A JSON value. Numbers written with a fractional part or exponent use the floating-point tag.</param>
    /// <returns>The bytes of the tagged value.</returns>
    /// <exception cref="ArgumentException">The input contains an invalid value or exceeds an encoding limit.</exception>
    public static byte[] Encode(JsonElement value) => Encode(value, [], double.MaxValue);

    /// <summary>Decodes exactly one tagged value, retaining integer and floating-point number kinds in its JSON representation.</summary>
    /// <param name="bytes">The input without a file header.</param>
    /// <returns>An independent JSON value. Floating-point zeros retain their sign.</returns>
    /// <exception cref="InvalidDataException">The input is malformed, exceeds a limit, or contains trailing bytes.</exception>
    public static JsonElement Decode(ReadOnlySpan<byte> bytes) => Decode(bytes, double.MaxValue);

    internal static byte[] Encode(JsonElement value, ReadOnlySpan<byte> prefix, double maximumMagnitude)
    {
        var output = new ArrayBufferWriter<byte>();
        output.Write(prefix);
        var budget = MaximumValues;
        Write(value, output, ref budget, 0, maximumMagnitude);
        return output.WrittenSpan.ToArray();
    }

    internal static JsonElement Decode(ReadOnlySpan<byte> bytes, double maximumMagnitude)
    {
        if (bytes.Length > MaximumBytes)
            throw BadData("The encoded value exceeds the byte limit.");
        var output = new ArrayBufferWriter<byte>();
        using (var json = new Utf8JsonWriter(output, new() { Encoder = JavaScriptEncoder.UnsafeRelaxedJsonEscaping }))
        {
            var reader = new Reader(bytes, maximumMagnitude);
            reader.Read(json, 0);
            if (!reader.IsEmpty)
                throw BadData("The encoded value has trailing bytes.");
        }
        // Parsing is required to return an independent JSON value with normal JsonElement semantics.
        using var document = JsonDocument.Parse(output.WrittenMemory);
        return document.RootElement.Clone();
    }

    private static void Write(JsonElement value, ArrayBufferWriter<byte> output, ref int budget, int depth, double maximumMagnitude)
    {
        if (depth > MaximumDepth || budget-- <= 0)
            throw Unencodable("The value count or nesting exceeds the encoding limit.");
        switch (value.ValueKind)
        {
            case JsonValueKind.Null:
                Reserve(output, 1)[0] = 0;
                break;
            case JsonValueKind.False:
                Reserve(output, 1)[0] = 1;
                break;
            case JsonValueKind.True:
                Reserve(output, 1)[0] = 2;
                break;
            case JsonValueKind.Number:
                WriteNumber(value, output, maximumMagnitude);
                break;
            case JsonValueKind.String:
                Reserve(output, 1)[0] = 6;
                WriteText(value.GetString()!, output);
                break;
            case JsonValueKind.Array:
                WriteCount(7, value.GetArrayLength(), output);
                foreach (var child in value.EnumerateArray())
                    Write(child, output, ref budget, depth + 1, maximumMagnitude);
                break;
            case JsonValueKind.Object:
                WriteCount(8, value.GetPropertyCount(), output);
                var names = new HashSet<string>(StringComparer.Ordinal);
                foreach (var property in value.EnumerateObject())
                {
                    var name = property.Name;
                    if (!names.Add(name))
                        throw Unencodable("An object property is repeated.");
                    WriteText(name, output);
                    Write(property.Value, output, ref budget, depth + 1, maximumMagnitude);
                }
                break;
            default:
                throw Unencodable("A JSON value is required.");
        }
    }

    private static void WriteNumber(JsonElement value, ArrayBufferWriter<byte> output, double maximumMagnitude)
    {
        var bytes = Reserve(output, 9);
        if (value.TryGetUInt64(out var unsigned))
        {
            bytes[0] = 4;
            BinaryPrimitives.WriteUInt64LittleEndian(bytes[1..], unsigned);
        }
        else if (value.TryGetInt64(out var signed) && signed != 0)
        {
            bytes[0] = 3;
            BinaryPrimitives.WriteInt64LittleEndian(bytes[1..], signed);
        }
        else
        {
            if (!value.TryGetDouble(out var real) || !double.IsFinite(real) || Math.Abs(real) > maximumMagnitude)
                throw Unencodable("A floating-point value is outside the supported range.");
            bytes[0] = 5;
            BinaryPrimitives.WriteDoubleLittleEndian(bytes[1..], real);
        }
    }

    private static void WriteCount(byte tag, int count, ArrayBufferWriter<byte> output)
    {
        if (count > MaximumCollectionItems)
            throw Unencodable("A collection exceeds the item limit.");
        var bytes = Reserve(output, 5);
        bytes[0] = tag;
        BinaryPrimitives.WriteUInt32LittleEndian(bytes[1..], (uint)count);
    }

    private static void WriteText(string text, ArrayBufferWriter<byte> output)
    {
        var count = Utf8.GetByteCount(text);
        if (count > MaximumStringBytes)
            throw Unencodable("A string exceeds the UTF-8 byte limit.");
        var bytes = Reserve(output, count + 4);
        BinaryPrimitives.WriteUInt32LittleEndian(bytes, (uint)count);
        Utf8.GetBytes(text, bytes[4..]);
    }

    private static Span<byte> Reserve(ArrayBufferWriter<byte> output, int length)
    {
        if (length > MaximumBytes - output.WrittenCount)
            throw Unencodable("The encoded value exceeds the byte limit.");
        var bytes = output.GetSpan(length)[..length];
        output.Advance(length);
        return bytes;
    }

    private static ArgumentException Unencodable(string message) => new(message, "value");
    private static InvalidDataException BadData(string message) => new(message);

    private ref struct Reader(ReadOnlySpan<byte> bytes, double maximumMagnitude)
    {
        private ReadOnlySpan<byte> _remaining = bytes;
        private int _budget = MaximumValues;
        internal readonly bool IsEmpty => _remaining.IsEmpty;

        internal void Read(Utf8JsonWriter json, int depth)
        {
            if (depth > MaximumDepth || _budget-- <= 0)
                throw BadData("The value count or nesting exceeds the decoding limit.");
            var tag = Take(1)[0];
            switch (tag)
            {
                case 0: json.WriteNullValue(); break;
                case 1: json.WriteBooleanValue(false); break;
                case 2: json.WriteBooleanValue(true); break;
                case 3: json.WriteNumberValue(BinaryPrimitives.ReadInt64LittleEndian(Take(8))); break;
                case 4: json.WriteNumberValue(BinaryPrimitives.ReadUInt64LittleEndian(Take(8))); break;
                case 5: ReadDouble(json); break;
                case 6: json.WriteStringValue(ReadText()); break;
                case 7: ReadCollection(json, depth, isObject: false); break;
                case 8: ReadCollection(json, depth, isObject: true); break;
                default: throw BadData("An unrecognized binary tag was encountered.");
            }
        }

        private void ReadDouble(Utf8JsonWriter json)
        {
            var value = BinaryPrimitives.ReadDoubleLittleEndian(Take(8));
            if (!double.IsFinite(value) || Math.Abs(value) > maximumMagnitude)
                throw BadData("A floating-point value is outside the supported range.");
            Span<byte> number = stackalloc byte[64];
            if (!value.TryFormat(number, out var written, "R", CultureInfo.InvariantCulture))
                throw BadData("A floating-point value could not be represented.");
            // Add a fractional marker to integral floats so the next encode uses the floating-point tag.
            if (number[..written].IndexOfAny((byte)'.', (byte)'E', (byte)'e') < 0)
            {
                number[written++] = (byte)'.';
                number[written++] = (byte)'0';
            }
            json.WriteRawValue(number[..written], skipInputValidation: true);
        }

        private void ReadCollection(Utf8JsonWriter json, int depth, bool isObject)
        {
            var count = BinaryPrimitives.ReadUInt32LittleEndian(Take(4));
            if (count > MaximumCollectionItems || count > _budget || count > _remaining.Length)
                throw BadData("A collection exceeds the item or remaining value limit.");
            if (!isObject)
            {
                json.WriteStartArray();
                for (var i = 0; i < count; i++)
                    Read(json, depth + 1);
                json.WriteEndArray();
                return;
            }
            json.WriteStartObject();
            var names = new HashSet<string>(StringComparer.Ordinal);
            for (var i = 0; i < count; i++)
            {
                var name = ReadText();
                if (!names.Add(name))
                    throw BadData("An object property is repeated.");
                json.WritePropertyName(name);
                Read(json, depth + 1);
            }
            json.WriteEndObject();
        }

        private string ReadText()
        {
            var length = BinaryPrimitives.ReadUInt32LittleEndian(Take(4));
            if (length > MaximumStringBytes)
                throw BadData("A string exceeds the UTF-8 byte limit.");
            var text = Take((int)length);
            try
            {
                return Utf8.GetString(text);
            }
            catch (DecoderFallbackException failure)
            {
                throw new InvalidDataException("A string contains invalid UTF-8.", failure);
            }
        }

        private ReadOnlySpan<byte> Take(int length)
        {
            if (length > _remaining.Length)
                throw BadData("The encoded value is truncated.");
            var value = _remaining[..length];
            _remaining = _remaining[length..];
            return value;
        }
    }
}
