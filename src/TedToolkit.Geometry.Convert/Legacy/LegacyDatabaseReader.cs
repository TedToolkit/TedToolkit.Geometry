// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the primitive and type-header reads in topology/database_io.rs.

using System.Buffers.Binary;
using System.Buffers.Text;

namespace TedToolkit.Geometry.Convert;

internal ref struct LegacyDatabaseReader(ReadOnlySpan<byte> bytes, LegacyDatabaseEncoding encoding, bool requireAsciiLineEnd = false)
{
    private const int MaximumLineSkip = 256;
    private readonly int _length = bytes.Length;
    private ReadOnlySpan<byte> _remaining = bytes;

    internal bool IsAscii => encoding == LegacyDatabaseEncoding.Ascii;
    internal int Position => _length - _remaining.Length;
    private bool IsBigEndian => encoding == LegacyDatabaseEncoding.BinaryBigEndian;
    internal byte PeekByte() => _remaining.IsEmpty ? throw Invalid("The database byte is missing.") : _remaining[0];
    internal byte ReadByte() => Take(1)[0];

    internal (long Type, int Dimension) ReadCurveHeader()
    {
        var type = ReadObjectType();
        if (IsAscii)
        {
            SkipLabelWord();
            SkipLabelWord();
        }
        var dimension = ReadUInt64();
        SkipLine();
        if (dimension is not (2 or 3))
            throw Invalid("The object header's curve dimension must be 2 or 3.");
        return (type, (int)dimension);
    }

    internal long ReadObjectType()
    {
        if (IsAscii)
        {
            SkipLabelWord();
            SkipLabelWord();
        }
        var type = ReadInt64();
        SkipLine();
        return type;
    }

    internal void EnsureAvailable(ulong count, int bytesPerItem)
    {
        if (count > (ulong)(_remaining.Length / bytesPerItem))
            throw Invalid("A stored count exceeds the remaining input.");
    }

    internal long ReadInt64()
    {
        if (!IsAscii)
            return unchecked((long)ReadUInt64());
        SkipSpace();
        if (!Utf8Parser.TryParse(_remaining, out long value, out var consumed))
            throw Invalid("Expected a signed integer.");
        _remaining = _remaining[consumed..];
        return value;
    }

    internal ulong ReadUInt64()
    {
        if (!IsAscii)
        {
            var bytes = Take(sizeof(ulong));
            return IsBigEndian ? BinaryPrimitives.ReadUInt64BigEndian(bytes) : BinaryPrimitives.ReadUInt64LittleEndian(bytes);
        }
        SkipSpace();
        if (!Utf8Parser.TryParse(_remaining, out ulong value, out var consumed))
            throw Invalid("Expected an unsigned integer.");
        _remaining = _remaining[consumed..];
        return value;
    }

    internal short ReadInt16()
    {
        if (!IsAscii)
        {
            var bytes = Take(sizeof(short));
            return IsBigEndian ? BinaryPrimitives.ReadInt16BigEndian(bytes) : BinaryPrimitives.ReadInt16LittleEndian(bytes);
        }
        SkipSpace();
        if (!Utf8Parser.TryParse(_remaining, out short value, out var consumed))
            throw Invalid("Expected a short integer.");
        _remaining = _remaining[consumed..];
        return value;
    }

    internal bool ReadFlag()
    {
        if (!IsAscii)
        {
            var bytes = Take(sizeof(int));
            return (IsBigEndian ? BinaryPrimitives.ReadInt32BigEndian(bytes) : BinaryPrimitives.ReadInt32LittleEndian(bytes)) != 0;
        }
        SkipSpace();
        if (!Utf8Parser.TryParse(_remaining, out int value, out var consumed))
            throw Invalid("Expected an integer flag.");
        _remaining = _remaining[consumed..];
        return value != 0;
    }

    internal double ReadDouble()
    {
        double value;
        if (IsAscii)
        {
            SkipSpace();
            if (!Utf8Parser.TryParse(_remaining, out value, out var consumed))
                throw Invalid("Expected a real number.");
            _remaining = _remaining[consumed..];
        }
        else
            value = BitConverter.Int64BitsToDouble(ReadInt64());
        return double.IsFinite(value) ? value : throw Invalid("Nonfinite real number.");
    }

    internal Vector3d ReadVector()
    {
        var result = new Vector3d(ReadDouble(), ReadDouble(), ReadDouble());
        SkipLine();
        return result;
    }

    internal double[] ReadKnots(int count)
    {
        var knots = new double[count];
        for (var i = 0; i < knots.Length; i++)
        {
            knots[i] = ReadDouble();
            SkipLine();
        }
        return knots;
    }

    internal Bounds2d ReadDomain()
    {
        var result = ReadBounds();
        if (!result.IsValid || !(result.Width > 0 && result.Height > 0) ||
            !double.IsFinite(result.Width) || !double.IsFinite(result.Height))
            throw Invalid("The stored UV domain is invalid.");
        return result;
    }

    internal Bounds2d ReadBounds()
    {
        var result = new Bounds2d(ReadDouble(), ReadDouble(), ReadDouble(), ReadDouble());
        SkipLine();
        return result;
    }

    internal ParameterInterval ReadInterval()
    {
        var lower = ReadDouble();
        var upper = ReadDouble();
        SkipLine();
        if (upper < lower || !double.IsFinite(upper - lower))
            throw Invalid("The stored parameter bounds are invalid.");
        return new(lower, upper);
    }

    internal void SkipLine()
    {
        if (!IsAscii)
            return;
        if (requireAsciiLineEnd)
        {
            _ = ReadRequiredAsciiLine();
            return;
        }
        var limit = Math.Min(MaximumLineSkip, _remaining.Length);
        var newline = _remaining[..limit].IndexOf((byte)'\n');
        _remaining = _remaining[(newline >= 0 ? newline + 1 : limit)..];
    }

    internal ReadOnlySpan<byte> ReadRequiredAsciiLine()
    {
        var limit = Math.Min(MaximumLineSkip, _remaining.Length);
        var newline = _remaining[..limit].IndexOf((byte)'\n');
        if (newline < 0)
            throw Invalid("A required ASCII record line is missing or too long.");
        var line = Take(newline + 1)[..newline];
        return line.EndsWith("\r"u8) ? line[..^1] : line;
    }

    internal void SkipLabelWord(int maximumBytes = MaximumLineSkip - 1)
    {
        SkipSpace();
        var length = 0;
        var limit = Math.Min(maximumBytes, _remaining.Length);
        while (length < limit && !IsSpace(_remaining[length]))
            length++;
        if (length == 0)
            throw Invalid("An object header ended before its labels.");
        _remaining = _remaining[length..];
    }

    internal ulong ReadHeaderUnsignedLong()
    {
        SkipSpace();
        var sign = PeekByte();
        if (sign is not ((byte)'+' or (byte)'-'))
            return ReadUInt64();

        _remaining = _remaining[1..];
        if (PeekByte() is < (byte)'0' or > (byte)'9')
            throw Invalid("Expected digits after the version sign.");
        var magnitude = ReadUInt64();
        return sign == '-' ? unchecked(0ul - magnitude) : magnitude;
    }

    private void SkipSpace()
    {
        var index = 0;
        while (index < _remaining.Length && IsSpace(_remaining[index]))
            index++;
        _remaining = _remaining[index..];
    }

    private static bool IsSpace(byte value) => value == ' ' || value is >= 9 and <= 13;

    private ReadOnlySpan<byte> Take(int length)
    {
        EnsureAvailable((ulong)length, 1);
        var result = _remaining[..length];
        _remaining = _remaining[length..];
        return result;
    }

    internal InvalidDataException Invalid(string reason) => new($"Legacy database byte {Position}. {reason}");
}
