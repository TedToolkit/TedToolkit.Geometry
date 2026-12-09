// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Buffers.Binary;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyCurveInVolumeTests
{
    private const string Header = "Object Type 14053\nCurve Dim 3\n";
    private const string UnknownVolume = "Object Type 23000";

    /// <summary>Evaluates both input spaces using the original curve framing and original Twist and affine map bytes.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_read_an_ascii_curve_with_a_twist_and_a_terminal_affine_map(bool parameters)
    {
        var frames = await ReadFrames();
        var bytes = frames.Write(parameters);
        var hash = parameters ? "5BC281011BAF694020773E666AC1457F21460C05C8575BF4BC7502192C77A1D3"
            : "E65D3862D75E2B0EFC973C3640F3CCDFD06052C0D265396728BDDCE5445EE415";
        await Assert.That(Digest(bytes)).IsEqualTo(hash);
        var (curve, read) = LegacyCurveReader.Read([.. bytes, 0x7e], frames.Version, LegacyDatabaseEncoding.Ascii);
        var volumeCurve = (CurveInVolume3d)curve;
        await Assert.That(read).IsEqualTo(bytes.Length);
        await Assert.That(volumeCurve.DomainStart).IsEqualTo(0);
        await Assert.That(volumeCurve.DomainEnd).IsEqualTo(1);
        await Assert.That(volumeCurve.InputSpace).IsEqualTo(parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        await Assert.That(volumeCurve.StoredBreaks.IsDefault).IsTrue();
        await Assert.That(volumeCurve.Source.Evaluate(.375)).IsEqualTo(new Point3d(.375, 0, 0));

        // Compose the native orientation and twist analytically, using b(t)=(t,0,0), followed by the stored affine rows.
        var (expectedPoint, expectedFirst, expectedSecond) = parameters
            ? (new Point3d(-6.353010209999998, 5.4639945682169255, 6.034664436756142),
                new Vector3d(.42990048887335347, -1.0028366829673043, .1874799872912079), default(Vector3d))
            : (new Point3d(-2.48731341410832, 3.397343595429445, 4.999719381093112),
                new Vector3d(-2.9204081404708426, 1.3324309103799192, 3.0089414870010214),
                new Vector3d(1.105043044262113, 3.2193799833206764, -4.84826068126878));
        var jet = volumeCurve.EvaluateJet(.375, SplineKnotSide.Right);
        await Assert.That(volumeCurve.Evaluate(.375).OffsetFrom(expectedPoint).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(jet.Position.OffsetFrom(expectedPoint).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(jet.FirstDerivative.Subtract(expectedFirst).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(jet.SecondDerivative.Subtract(expectedSecond).Length).IsLessThanOrEqualTo(2e-11);
    }

    /// <summary>Preserves both the pinned cache example's classifications and a present empty cache.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_the_authored_break_table(bool empty)
    {
        var frames = await ReadFrames();
        // crv_in_volume.rs::cached stores these four parameters and the corresponding native continuity codes.
        var cache = empty ? "0 Breaks\n" : "4 Breaks\n0 0.25 0.5 1\n1 7 3 1\n";
        var bytes = frames.Write(parameters: false, cache);
        var (curve, read) = LegacyCurveReader.Read([.. bytes, 0x7e], frames.Version, LegacyDatabaseEncoding.Ascii);
        var volumeCurve = (CurveInVolume3d)curve;
        CurveInVolumeBreak[] expected = empty ? [] :
        [
            new(0, CurveInVolumeContinuity.Discontinuous),
            new(.25, CurveInVolumeContinuity.C1),
            new(.5, CurveInVolumeContinuity.G1),
            new(1, CurveInVolumeContinuity.Discontinuous),
        ];
        await Assert.That(read).IsEqualTo(bytes.Length);
        await Assert.That(volumeCurve.StoredBreaks.IsDefault).IsFalse();
        await Assert.That(volumeCurve.StoredBreaks.SequenceEqual(expected)).IsTrue();
    }

    /// <summary>Refuses unknown volume and continuity codes, truncated data, and nonspatial records.</summary>
    [Test]
    public async Task Should_refuse_corrupt_or_nonspatial_curves_in_a_volume()
    {
        var frames = await ReadFrames();
        var unknown = Encoding.ASCII.GetBytes(Header + frames.NativeCurve);
        var truncatedMap = Encoding.ASCII.GetBytes(Header + frames.Prefix +
            frames.Map[..frames.Map.LastIndexOf("0 : 1 = with OrientMap", StringComparison.Ordinal)]);
        var unknownContinuity = frames.Write(parameters: true, "2 Breaks\n0 1\n1 14\n");
        var truncatedCache = frames.Write(parameters: true, "2 Breaks\n0 1\n1\n");
        var nonspatial = Encoding.ASCII.GetBytes((Header + frames.Prefix + frames.Map)
            .Replace("Object Type 14053\nCurve Dim 3", "Object Type 14053\nCurve Dim 2", StringComparison.Ordinal));

        foreach (var bytes in new[] { unknown, nonspatial })
            await Assert.That(() => LegacyCurveReader.Read(bytes, frames.Version, LegacyDatabaseEncoding.Ascii))
                .Throws<NotSupportedException>();
        foreach (var bytes in new[] { truncatedMap, unknownContinuity, truncatedCache })
            await Assert.That(() => LegacyCurveReader.Read(bytes, frames.Version, LegacyDatabaseEncoding.Ascii))
                .Throws<InvalidDataException>();
    }

    /// <summary>Reads the native mixed binary envelope, map chain and break table in both byte orders.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_read_binary_curves_in_a_volume(bool bigEndian)
    {
        var frames = await ReadFrames();
        var encoding = bigEndian ? LegacyDatabaseEncoding.BinaryBigEndian : LegacyDatabaseEncoding.BinaryLittleEndian;
        var basis = new BSplineCurve(1, [new(0, 0, 0), new(1, 0, 0)], [0, 0, 1, 1]);
        using var bytes = new MemoryStream();
        WriteLong(14053);
        WriteLong(3);
        WriteFlag(false);
        bytes.Write(LegacyCurveWriter.Write(basis, frames.Version, encoding));
        bytes.Write("0 InParamSpace: 0=Curve in Volume's ParamSpace, 1=Curve in InSpace\n"u8);
        foreach (var line in frames.Map.Split('\n', StringSplitOptions.RemoveEmptyEntries))
        {
            if (line.StartsWith("Object Type ", StringComparison.Ordinal))
                WriteLong(long.Parse(line[12..], CultureInfo.InvariantCulture));
            else if (line.Contains("Map, 0 = without", StringComparison.Ordinal))
                WriteFlag(line[0] == '1');
            else
            {
                var end = line.IndexOf("TwistVolume", StringComparison.Ordinal);
                if (end < 0)
                    end = line.IndexOf("Transform", StringComparison.Ordinal);
                foreach (var number in line[..end].Split(' ', StringSplitOptions.RemoveEmptyEntries))
                    WriteDouble(double.Parse(number, CultureInfo.InvariantCulture));
            }
        }
        WriteLong(3);
        WriteDouble(0);
        WriteDouble(.5);
        WriteDouble(1);
        WriteLong(1);
        WriteLong(7);
        WriteLong(1);

        var input = bytes.ToArray();
        var (curve, read) = LegacyCurveReader.Read([.. input, 0x7e], frames.Version, encoding);
        var embedded = (CurveInVolume3d)curve;
        var (ascii, _) = LegacyCurveReader.Read(frames.Write(parameters: false), frames.Version, LegacyDatabaseEncoding.Ascii);
        var expected = ascii.EvaluateJet(.375, SplineKnotSide.Right);
        var jet = embedded.EvaluateJet(.375, SplineKnotSide.Right);
        await Assert.That(read).IsEqualTo(input.Length);
        await Assert.That(embedded.InputSpace).IsEqualTo(VolumeInputSpace.Model);
        await Assert.That(embedded.StoredBreaks.SequenceEqual([
            new(0, CurveInVolumeContinuity.Discontinuous), new(.5, CurveInVolumeContinuity.C1),
            new(1, CurveInVolumeContinuity.Discontinuous)])).IsTrue();
        await Assert.That(jet.Position.OffsetFrom(expected.Position).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(jet.FirstDerivative.Subtract(expected.FirstDerivative).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(jet.SecondDerivative.Subtract(expected.SecondDerivative).Length).IsLessThanOrEqualTo(2e-11);
        await Assert.That(() => LegacyCurveReader.Read(input.AsSpan(0, input.Length - 1), frames.Version, encoding))
            .Throws<InvalidDataException>();

        void WriteFlag(bool value)
        {
            Span<byte> data = stackalloc byte[sizeof(int)];
            // The pinned x86-64 writer stores individual Boolean values in host order.
            BinaryPrimitives.WriteInt32LittleEndian(data, value ? 1 : 0);
            bytes.Write(data);
        }

        void WriteLong(long value)
        {
            Span<byte> data = stackalloc byte[sizeof(long)];
            if (bigEndian)
                BinaryPrimitives.WriteInt64BigEndian(data, value);
            else
                BinaryPrimitives.WriteInt64LittleEndian(data, value);
            bytes.Write(data);
        }

        void WriteDouble(double value) => WriteLong(BitConverter.DoubleToInt64Bits(value));
    }

    private static async Task<VolumeCurveFrames> ReadFrames()
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        using var curveFile = JsonDocument.Parse(await File.ReadAllBytesAsync(Path.Combine(directory, "legacy_curve_in_volume.json")));
        var native = curveFile.RootElement.GetProperty("cases").EnumerateArray()
            .Single(row => row.GetProperty("name").GetString() == "read_unknown_volume_type").GetProperty("inputs");
        var original = native.GetProperty("text").GetString()!;
        await Assert.That(Digest(Encoding.ASCII.GetBytes(original)))
            .IsEqualTo("88AAFC9D313CD6E04F8D49A8B8E2FCDA1CCBC1A0C0B8F5A2DC7770198F5FD5C2");
        using var volumeFile = JsonDocument.Parse(await File.ReadAllBytesAsync(Path.Combine(directory, "legacy_affine_volume_surfaces.json")));
        var map = volumeFile.RootElement.EnumerateArray().Single(row => row.GetProperty("name").GetString() == "seed2857/15");
        var mapBytes = System.Convert.FromHexString(map.GetProperty("hex").GetString()!);
        await Assert.That(Digest(mapBytes)).IsEqualTo("F8DE9715F8877619077E187C834E75646CBC08B396416E97EE34BC093729BA36");
        var raw = Encoding.ASCII.GetString(mapBytes);
        return new(native.GetProperty("version").GetUInt64(), original,
            original[..original.IndexOf(UnknownVolume, StringComparison.Ordinal)],
            raw[raw.IndexOf("Object Type 22011", StringComparison.Ordinal)..]);
    }

    private static string Digest(byte[] bytes) => System.Convert.ToHexString(SHA256.HashData(bytes));

    private sealed record VolumeCurveFrames(ulong Version, string NativeCurve, string Prefix, string Map)
    {
        public byte[] Write(bool parameters, string? cache = null)
        {
            var frame = parameters ? Prefix : Prefix.Replace("1 InParamSpace", "0 InParamSpace", StringComparison.Ordinal);
            if (cache is not null)
                frame = frame.Replace("1 Has knots flag", "0 Has knots flag", StringComparison.Ordinal);
            return Encoding.ASCII.GetBytes(Header + frame + Map + cache);
        }
    }
}
