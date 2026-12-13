// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBallPatchTests
{
    /// <summary>Writes and replays the native ball patch definition and embedded spline, with the original chart and jets.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_round_trip_the_typed_ball_patch_with_its_original_chart(LegacyDatabaseEncoding encoding)
    {
        var octant = BallPatchSurfaceTests.CreatePatch();
        if (!octant.TryOffset(.5, out var patch))
            throw new InvalidOperationException("The native comparison octant requires a positive offset.");
        var expected = Pack(patch, encoding, patch.Label.Radius);
        var bytes = LegacySurfaceWriter.Write(patch, 42, encoding);
        await Assert.That(bytes.SequenceEqual(expected)).IsTrue();

        var (surface, domain, consumed) = LegacySurfaceReader.Read([.. expected, 0x7e], 42, encoding);
        await Assert.That(consumed).IsEqualTo(expected.Length);
        await Assert.That(domain).IsEqualTo(new Bounds2d(0, 0, 1, 1));
        var restored = (BallPatchSurface3d)surface;
        await Assert.That(restored.Label).IsEqualTo(patch.Label);
        await Assert.That(restored.Spline.KnotsU.SequenceEqual(patch.Spline.KnotsU)).IsTrue();
        await Assert.That(restored.Spline.KnotsV.SequenceEqual(patch.Spline.KnotsV)).IsTrue();
        var reference = await SolidCoreReference.ReadObservations("surface_distance_bounds",
            "TEDTOOLKIT_SURFACE_DISTANCE_BOUNDS_SOLIDCORE_REFERENCE");
        var row = reference["ball-patch-outward"];
        var (point, du, dv) = restored.EvaluateWithDerivatives(.23, .41);
        await Assert.That(restored.Label.Radius).IsEqualTo(row[0]);
        await Assert.That(point.OffsetFrom(new(row[4], row[5], row[6])).Length).IsLessThan(1e-12);
        await Assert.That(du.Subtract(new(row[7], row[8], row[9])).Length).IsLessThan(1e-12);
        await Assert.That(dv.Subtract(new(row[10], row[11], row[12])).Length).IsLessThan(1e-12);
    }

    /// <summary>Rejects a zero radius before admitting an otherwise valid spherical net.</summary>
    [Test]
    public async Task Should_refuse_a_ball_patch_with_a_zero_radius()
    {
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryBigEndian;
        var bytes = Pack(BallPatchSurfaceTests.CreatePatch(), encoding, radius: 0);
        await Assert.That(() => LegacySurfaceReader.Read(bytes, 42, encoding)).Throws<InvalidDataException>();
    }

    /// <summary>Rejects a positive radius that disagrees with the spline's certified sphere.</summary>
    [Test]
    public async Task Should_refuse_a_rational_net_that_is_not_on_its_declared_sphere()
    {
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryBigEndian;
        var patch = BallPatchSurfaceTests.CreatePatch();
        var bytes = Pack(patch, encoding, radius: patch.Label.Radius + .5);
        await Assert.That(() => LegacySurfaceReader.Read(bytes, 42, encoding)).Throws<InvalidDataException>();
    }

    private static byte[] Pack(BallPatchSurface3d patch, LegacyDatabaseEncoding encoding, double radius)
    {
        // geometry_write.rs writes four reals, then b_spline_surface/p1.rs writes its untyped version 42 body.
        var spline = patch.Spline;
        var center = patch.Label.Center;
        if (encoding == LegacyDatabaseEncoding.Ascii)
        {
            var text = new StringBuilder("Object Type 15042\n");
            text.Append(CultureInfo.InvariantCulture, $"{center.X:G17} {center.Y:G17} {center.Z:G17} {radius:G17}  SmBallPatch centre, radius\n");
            text.Append("2 2\n2 2\n1\n1\n9\n");
            for (var i = 0; i < spline.ControlPoints.Length; i++)
            {
                var p = spline.ControlPoints[i];
                var w = spline.Weights[i];
                text.Append(CultureInfo.InvariantCulture, $"{p.X * w:G17} {p.Y * w:G17} {p.Z * w:G17} {w:G17}\n");
            }
            text.Append("0\n0\n0\n1\n1\n1\n0\n0\n0\n1\n1\n1\n");
            return Encoding.ASCII.GetBytes(text.ToString());
        }

        using var output = new MemoryStream();
        var buffer = new byte[sizeof(long)];
        var big = encoding == LegacyDatabaseEncoding.BinaryBigEndian;
        Long(15042);
        Real(center.X);
        Real(center.Y);
        Real(center.Z);
        Real(radius);
        Long(2);
        Long(2);
        Short(2);
        Short(2);
        Short(1);
        Long(1);
        Long(9);
        for (var i = 0; i < spline.ControlPoints.Length; i++)
        {
            var p = spline.ControlPoints[i];
            var w = spline.Weights[i];
            Real(p.X * w);
            Real(p.Y * w);
            Real(p.Z * w);
            Real(w);
        }
        foreach (var value in new[] { 0d, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1, 1 })
            Real(value);
        return output.ToArray();

        void Real(double value) => Long(BitConverter.DoubleToInt64Bits(value));

        void Long(long value)
        {
            if (big)
                BinaryPrimitives.WriteInt64BigEndian(buffer, value);
            else
                BinaryPrimitives.WriteInt64LittleEndian(buffer, value);
            output.Write(buffer, 0, sizeof(long));
        }

        void Short(short value)
        {
            if (big)
                BinaryPrimitives.WriteInt16BigEndian(buffer, value);
            else
                BinaryPrimitives.WriteInt16LittleEndian(buffer, value);
            output.Write(buffer, 0, sizeof(short));
        }
    }
}
