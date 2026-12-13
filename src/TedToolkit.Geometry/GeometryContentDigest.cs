// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts geom/content.rs and the curve and surface Content writers of the pinned SolidCore kernel.

using System.Buffers.Binary;

namespace TedToolkit.Geometry;

/// <summary>Computes a content identifier from the geometry fields of a supported value.</summary>
public static class GeometryContent
{
    /// <summary>Gets the 128-bit content identifier of a three-dimensional B-spline curve, or null for an unsupported representation.</summary>
    /// <remarks>Identifiers are for in-process use. Expanded knots are used as stored. Rational poles must have a lossless homogeneous representation.</remarks>
    public static UInt128? GetContentId(this ICurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (curve is not BSplineCurve spline)
            return null;
        var d = new GeometryContentDigest();
        d.WriteWord(1); // CurveKind::BSpline
        d.WriteWord(0xB5C);
        d.WriteWord(3); // image dimension
        d.WriteFlag(true); // stored NURB
        d.WriteWord(0xC0);
        if (!d.WritePoles(spline.ControlPoints, spline.Weights))
            return null;
        d.WriteWord((ulong)(spline.ControlPoints.Length - 1));
        d.WriteWord((ulong)spline.Degree);
        d.WriteDoubles(spline.Knots);
        d.WriteWord((ulong)(spline.Knots.Length - 1));
        d.WriteFlag(false); // default evaluation clamps to the domain
        d.WriteWord(1); // KnotType::Unspecified
        d.WriteWord(6); // BSplineCurveForm::Unspecified
        return d.Finish();
    }

    /// <summary>Gets the 128-bit content identifier of a tensor-product B-spline surface, or null for an unsupported representation.</summary>
    /// <remarks>Identifiers are for in-process use. Both expanded knot vectors and every homogeneous control row participate.</remarks>
    public static UInt128? GetContentId(this ISurface3d surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (surface is not BSplineSurface spline)
            return null;
        var d = new GeometryContentDigest();
        d.WriteWord(1); // SurfaceKind::BSpline
        d.WriteWord(0xB55);
        d.WriteFlag(true);
        d.WriteWord(0x50);
        var countU = spline.ControlPointCountU;
        var countV = spline.ControlPointCountV;
        d.WriteWord((ulong)countU);
        for (var u = 0; u < countU; u++)
        {
            var start = u * countV;
            var weights = spline.Weights.IsEmpty ? default : spline.Weights.Slice(start, countV);
            if (!d.WritePoles(spline.ControlPoints.Slice(start, countV), weights))
                return null;
        }
        d.WriteWord((ulong)(countU - 1));
        d.WriteWord((ulong)(countV - 1));
        d.WriteWord((ulong)spline.DegreeU);
        d.WriteWord((ulong)spline.DegreeV);
        d.WriteDoubles(spline.KnotsU);
        d.WriteWord((ulong)(spline.KnotsU.Length - 1));
        d.WriteDoubles(spline.KnotsV);
        d.WriteWord((ulong)(spline.KnotsV.Length - 1));
        d.WriteWord(1); // KnotType::Unspecified
        d.WriteWord(9); // BSplineSurfaceForm::Unspecified
        return d.Finish();
    }
}

/// <summary>Evaluates the stream of little-endian coefficients at the two keys in geom/content.rs.</summary>
internal struct GeometryContentDigest
{
    private const ulong Prime = (1UL << 61) - 1;
    private const ulong HighKey = 0x043F6A8885A308D4;
    private const ulong LowKey = 0x13198A2E03707344;
    private ulong _high;
    private ulong _low;
    private ulong _length;
    private uint _pending;
    private int _held;

    internal void WriteBytes(ReadOnlySpan<byte> bytes)
    {
        _length = unchecked(_length + (ulong)bytes.Length);
        foreach (var value in bytes)
        {
            _pending |= (uint)value << (8 * _held);
            if (++_held == 4)
            {
                AddCoefficient(_pending);
                _held = 0;
                _pending = 0;
            }
        }
    }

    internal void WriteWord(ulong value)
    {
        if (_held == 0)
        {
            _length = unchecked(_length + 8);
            AddCoefficient(unchecked((uint)value));
            AddCoefficient(value >> 32);
            return;
        }
        Span<byte> bytes = stackalloc byte[8];
        BinaryPrimitives.WriteUInt64LittleEndian(bytes, value);
        WriteBytes(bytes);
    }

    internal void WriteFlag(bool value) => WriteWord(value ? 1UL : 0UL);
    internal void WriteDouble(double value) => WriteWord(BitConverter.DoubleToUInt64Bits(value));

    internal void WriteDoubles(ReadOnlySpan<double> values)
    {
        WriteWord((ulong)values.Length);
        foreach (var value in values)
            WriteDouble(value);
    }

    internal bool WritePoles(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights)
    {
        WriteWord((ulong)points.Length);
        for (var i = 0; i < points.Length; i++)
        {
            var (x, y, z) = points[i];
            var w = -double.MaxValue; // nlib::NOW for polynomial control points
            if (!weights.IsEmpty)
            {
                w = weights[i];
                // The managed net stores Cartesian poles. Two distinct Cartesian values
                // can round to one homogeneous numerator, which cannot identify them both.
                if (x * w / w != x || y * w / w != y || z * w / w != z)
                    return false;
                x *= w;
                y *= w;
                z *= w;
            }
            WriteDouble(x);
            WriteDouble(y);
            WriteDouble(z);
            WriteDouble(w);
        }
        return true;
    }

    internal readonly UInt128 Finish()
    {
        var copy = this;
        if (_held != 0)
            copy.AddCoefficient(_pending);
        var count = (_length & Prime) + (_length >> 61);
        copy.AddCoefficient(count >= Prime ? count - Prime : count);
        return ((UInt128)copy._high << 64) | copy._low;
    }

    private void AddCoefficient(ulong coefficient)
    {
        _high = Advance(_high, HighKey, coefficient);
        _low = Advance(_low, LowKey, coefficient);
    }

    private static ulong Advance(ulong accumulator, ulong key, ulong coefficient)
    {
        var product = (UInt128)accumulator * key;
        var folded = (ulong)(product & Prime) + (ulong)(product >> 61);
        if (folded >= Prime)
            folded -= Prime;
        var result = folded + coefficient;
        return result >= Prime ? result - Prime : result;
    }
}
