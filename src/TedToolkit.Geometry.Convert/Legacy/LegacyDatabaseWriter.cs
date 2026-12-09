// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the primitive and type-header writes in topology/database_io.rs.

using System.Buffers;
using System.Buffers.Binary;
using System.Buffers.Text;

namespace TedToolkit.Geometry.Convert;

internal sealed class LegacyDatabaseWriter(LegacyDatabaseEncoding encoding)
{
    private readonly ArrayBufferWriter<byte> _buffer = new();
    internal bool IsAscii => encoding == LegacyDatabaseEncoding.Ascii;
    private bool IsBigEndian => encoding == LegacyDatabaseEncoding.BinaryBigEndian;

    internal byte[] ToArray() => _buffer.WrittenSpan.ToArray();

    internal void AppendRecord(ReadOnlySpan<byte> bytes) => _buffer.Write(bytes);

    internal void WriteByte(byte value)
    {
        _buffer.GetSpan(1)[0] = value;
        _buffer.Advance(1);
    }

    internal void WriteCurveHeader(long type, int dimension)
    {
        WriteObjectType(type);
        Text("Curve Dim "u8);
        LongField(dimension);
    }

    internal void WriteObjectType(long type)
    {
        Text("Object Type "u8);
        LongField(type);
    }

    internal void Text(ReadOnlySpan<byte> bytes)
    {
        if (IsAscii)
            _buffer.Write(bytes);
    }

    internal void LongField(long value)
    {
        WriteInt64(value);
        Text("\n"u8);
    }

    internal void UnsignedLongField(ulong value)
    {
        if (!IsAscii || value <= long.MaxValue)
        {
            LongField(unchecked((long)value));
            return;
        }
        if (!Utf8Formatter.TryFormat(value, _buffer.GetSpan(20), out var written))
            throw new ArithmeticException("The database integer could not be formatted.");
        _buffer.Advance(written);
        Text("\n"u8);
    }

    internal void ShortField(short value)
    {
        if (IsAscii)
            LongField(value);
        else
            WriteInt16(value);
    }

    internal void LongPair(long first, long second)
    {
        WriteInt64(first);
        Text(" "u8);
        LongField(second);
    }

    internal void ShortPair(short first, short second)
    {
        if (IsAscii)
            LongPair(first, second);
        else
        {
            WriteInt16(first);
            WriteInt16(second);
        }
    }

    private void WriteInt16(short value)
    {
        var bytes = _buffer.GetSpan(sizeof(short));
        if (IsBigEndian)
            BinaryPrimitives.WriteInt16BigEndian(bytes, value);
        else
            BinaryPrimitives.WriteInt16LittleEndian(bytes, value);
        _buffer.Advance(sizeof(short));
    }

    internal void FlagField(bool value, bool nativeOrder = false)
    {
        if (nativeOrder && !IsAscii)
        {
            // Native WriteBoolean uses host order even when numeric geometry fields are byte swapped.
            var bytes = _buffer.GetSpan(sizeof(int));
            BitConverter.TryWriteBytes(bytes, value ? 1 : 0);
            _buffer.Advance(sizeof(int));
            return;
        }
        WriteFlag(value);
        Text("\n"u8);
    }

    internal void WriteFlag(bool value)
    {
        if (IsAscii)
            WriteInt64(value ? 1 : 0);
        else
        {
            var bytes = _buffer.GetSpan(sizeof(int));
            if (IsBigEndian)
                BinaryPrimitives.WriteInt32BigEndian(bytes, value ? 1 : 0);
            else
                BinaryPrimitives.WriteInt32LittleEndian(bytes, value ? 1 : 0);
            _buffer.Advance(sizeof(int));
        }
    }

    internal void Reals(ReadOnlySpan<double> values)
    {
        for (var i = 0; i < values.Length; i++)
        {
            if (i > 0)
                Text(" "u8);
            WriteDouble(values[i]);
        }
        Text("\n"u8);
    }

    internal void Vector(Vector3d value) => Reals([value.X, value.Y, value.Z]);

    internal void Domain(Bounds2d domain) => Reals([domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y]);

    internal void Knots(ReadOnlySpan<double> knots)
    {
        foreach (var knot in knots)
            Reals([knot]);
    }

    internal void CartesianControls(ReadOnlySpan<Point3d> controls)
    {
        foreach (var point in controls)
        {
            if (point.Z == double.MaxValue)
                throw new ArithmeticException("A spline Z coordinate coincides with the legacy no-Z marker.");
            Vector(point.OffsetFrom(default));
        }
    }

    internal void HomogeneousControls(ReadOnlySpan<HomogeneousPoint3d> controls, int dimension, bool rational = true)
    {
        var scale = 1d;
        foreach (var control in controls)
            if (control.Weight == -double.MaxValue || dimension == 3 && control.Numerator.Z == double.MaxValue)
                scale = .5;
        Span<double> values = stackalloc double[4];
        foreach (var control in controls)
        {
            values[0] = Scale(control.Numerator.X);
            values[1] = Scale(control.Numerator.Y);
            values[2] = Scale(control.Numerator.Z);
            if (rational)
                values[dimension] = Scale(control.Weight);
            Reals(values[..(dimension + (rational ? 1 : 0))]);
        }

        double Scale(double value)
        {
            var scaled = value * scale;
            return scaled / scale == value
                ? scaled : throw new ArithmeticException("A scaled legacy homogeneous coordinate loses precision.");
        }
    }

    internal void WriteDouble(double value)
    {
        if (!double.IsFinite(value))
            throw new ArithmeticException("The database cannot represent a nonfinite geometry coordinate.");
        if (!IsAscii)
        {
            WriteInt64(BitConverter.DoubleToInt64Bits(value));
            return;
        }
        if (!Utf8Formatter.TryFormat(value, _buffer.GetSpan(32), out var written, new StandardFormat('G', 17)))
            throw new ArithmeticException("The database real could not be formatted.");
        _buffer.Advance(written);
    }

    internal void WriteInt64(long value)
    {
        if (IsAscii)
        {
            if (!Utf8Formatter.TryFormat(value, _buffer.GetSpan(20), out var written))
                throw new ArithmeticException("The database integer could not be formatted.");
            _buffer.Advance(written);
            return;
        }
        var bytes = _buffer.GetSpan(sizeof(long));
        if (IsBigEndian)
            BinaryPrimitives.WriteInt64BigEndian(bytes, value);
        else
            BinaryPrimitives.WriteInt64LittleEndian(bytes, value);
        _buffer.Advance(sizeof(long));
    }
}
