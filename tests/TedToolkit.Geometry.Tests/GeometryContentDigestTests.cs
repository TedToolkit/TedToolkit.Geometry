// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the stream inputs in geom/content.rs and two saved native control-net rows.

using System.Buffers.Binary;
using System.Globalization;
using System.Numerics;

namespace TedToolkit.Geometry.Tests;

internal sealed class GeometryContentDigestTests
{
    private static readonly ulong[] NativeWords = [1, ulong.MaxValue, 0, 1UL << 61, 0x0123456789ABCDEF];

    [Test]
    public async Task A_word_at_every_alignment_should_hash_the_same_bytes_and_length()
    {
        // The words and the three-byte prefix are from geom/content.rs::the_digest_is_of_the_byte_stream.
        string[] expected =
        [
            "10a6e08637e151ac0d9a130278ec1b5e", "11037c499f21b74b159b08c00fd35bf6",
            "0f51552d8817e629114f5e3fc94e7fe4", "02a80d266ab53ab714e17fd1be0a1e60", "0fc9d1580a34a4ae137ea40263f479a7",
        ];
        byte[] prefix = [7, 8, 9, 10];
        for (var lead = 0; lead <= prefix.Length; lead++)
        {
            var stream = new byte[lead + NativeWords.Length * sizeof(ulong)];
            Array.Copy(prefix, stream, lead);
            var words = new GeometryContentDigest();
            words.WriteBytes(prefix.AsSpan(0, lead));
            for (var i = 0; i < NativeWords.Length; i++)
            {
                words.WriteWord(NativeWords[i]);
                BinaryPrimitives.WriteUInt64LittleEndian(stream.AsSpan(lead + 8 * i), NativeWords[i]);
            }
            await Assert.That(words.Finish().ToString("x32")).IsEqualTo(expected[lead]);
            await Assert.That(words.Finish()).IsEqualTo(Reference(stream));
            for (var split = 0; split <= stream.Length; split++)
            {
                var bytes = new GeometryContentDigest();
                bytes.WriteBytes(stream.AsSpan(0, split));
                await Assert.That(bytes.Finish()).IsEqualTo(Reference(stream[..split]));
                bytes.WriteBytes(stream.AsSpan(split));
                await Assert.That(bytes.Finish()).IsEqualTo(words.Finish());
            }
        }
    }

    [Test]
    public async Task Zero_padding_count_and_nonfinite_float_payloads_should_survive_the_stream()
    {
        var ids = new HashSet<UInt128>();
        for (var n = 0; n < 10; n++)
        {
            var zeros = new GeometryContentDigest();
            zeros.WriteBytes(new byte[n]);
            await Assert.That(ids.Add(zeros.Finish())).IsTrue();
        }
        ulong[] bits = [0, 1UL << 63, 0x3FF0000000000000, 0x3FF0000000000001,
            0x7FF8000000000001, 0x7FF8000000000002, 0x7FF0000000000000, 0xFFF0000000000000];
        ids.Clear();
        foreach (var pattern in bits)
        {
            var d = new GeometryContentDigest();
            d.WriteDouble(BitConverter.UInt64BitsToDouble(pattern));
            var bytes = new byte[8];
            BinaryPrimitives.WriteUInt64LittleEndian(bytes, pattern);
            await Assert.That(d.Finish()).IsEqualTo(Reference(bytes));
            await Assert.That(ids.Add(d.Finish())).IsTrue();
        }
    }

    [Test]
    public async Task Public_spline_ids_should_encode_the_native_control_nets_in_their_own_domains()
    {
        // Complete saved N_LIB rows in crates/goldens/expected, not reconstructed controls.
        // nlib.crv_basic.jsonl: DropCurveCurve_compress. The native pole weight is NOW.
        Point3d[] points = [new(55672.00034469693, 1527.8000000002135, -820), new(55672.00029533735, 1612.37812176218, -820)];
        double[] knots = [0, 0, 84.5781217619809, 84.5781217619809];
        ICurve3d curve = new BSplineCurve(1, points, knots);
        await Assert.That(curve.GetContentId()).IsEqualTo((UInt128?)Hex("0dbf13ee92e74b720ec75ddd0bd4119f"));
        await Assert.That(new BSplineCurve(1, points, knots).GetContentId()).IsEqualTo(curve.GetContentId());
        // nlib.srf_basic.jsonl: copy_into_storage. Its net is traversed in (U,V) order.
        Point3d[] net = [new(-5, -3, 0), new(-5, 3, 0), new(5, -3, 0), new(5, 3, 0)];
        double[] unitKnots = [0, 0, 1, 1];
        ISurface3d surface = new BSplineSurface(1, 1, net, unitKnots, unitKnots);
        await Assert.That(surface.GetContentId()).IsEqualTo((UInt128?)Hex("01832dcc98ea5a761b5dfe4e929b058d"));
        (net[1], net[2]) = (net[2], net[1]);
        await Assert.That(new BSplineSurface(1, 1, net, unitKnots, unitKnots).GetContentId() != surface.GetContentId()).IsTrue();
        knots[2] = knots[3] = Math.BitIncrement(knots[3]);
        await Assert.That(new BSplineCurve(1, points, knots).GetContentId() != curve.GetContentId()).IsTrue();
    }

    [Test]
    public async Task Rational_weights_should_write_homogeneous_poles_and_refuse_an_ambiguous_cartesian_mapping()
    {
        double[] knots = [0, 0, 1, 1];
        Point3d[] points = [new(1, -2, 4), new(2, 0, 1)];
        var rational = new BSplineCurve(1, points, knots, [2, 3]);
        await Assert.That(rational.GetContentId()).IsEqualTo((UInt128?)Hex("133f4e3971f2a2ba1f9e7e2a7fdd40d2"));
        await Assert.That(new BSplineCurve(1, points, knots, [1, 1]).GetContentId() != new BSplineCurve(1, points, knots).GetContentId()).IsTrue();
        points[0] = new(double.Epsilon, 0, 0);
        await Assert.That(new BSplineCurve(1, points, knots, [.5, 1]).GetContentId()).IsNull();
        points[0] = new(double.MaxValue, 0, 0);
        await Assert.That(new BSplineCurve(1, points, knots, [2, 1]).GetContentId()).IsNull();
        await Assert.That(new Parabola3d(Frame3d.Identity, 1).GetContentId()).IsNull();
    }

    private static UInt128 Hex(string value) => UInt128.Parse(value, NumberStyles.HexNumber, CultureInfo.InvariantCulture);

    // An independent arbitrary-precision polynomial evaluation, without the production Mersenne fold or pending word state.
    private static UInt128 Reference(byte[] bytes)
    {
        var coefficients = new List<uint>();
        for (var offset = 0; offset < bytes.Length; offset += 4)
        {
            uint coefficient = 0;
            for (var digit = 0; digit < 4 && offset + digit < bytes.Length; digit++)
                coefficient |= (uint)bytes[offset + digit] << (8 * digit);
            coefficients.Add(coefficient);
        }
        coefficients.Add((uint)bytes.Length);
        var prime = (BigInteger.One << 61) - 1;
        ulong Evaluate(ulong key)
        {
            BigInteger value = 0;
            foreach (var coefficient in coefficients)
                value = (value * key + coefficient) % prime;
            return (ulong)value;
        }
        return ((UInt128)Evaluate(0x043F6A8885A308D4) << 64) | Evaluate(0x13198A2E03707344);
    }
}
