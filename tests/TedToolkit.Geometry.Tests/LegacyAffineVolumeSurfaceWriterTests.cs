// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/srf_in_volume.rs and replays the pinned #2857 writer records.

using System.Buffers.Binary;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyAffineVolumeSurfaceWriterTests
{
    /// <summary>Writes the native ASCII wrapper and preserves the affine matrix, held spline and mapped first partials.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_round_trip_a_plain_archived_ascii_affine_volume_surface(bool parameters)
    {
        var (version, surface, _) = await ReadArchive(parameters);
        var bytes = LegacySurfaceWriter.Write(surface, version, LegacyDatabaseEncoding.Ascii);
        var text = Encoding.ASCII.GetString(bytes);
        var flag = parameters ? '1' : '0';
        await Assert.That(text.StartsWith("Object Type 15218\n SrfInVolume->BaseSurface \nObject Type 15002\n",
            StringComparison.Ordinal)).IsTrue();
        await Assert.That(text.Contains($"\n{flag} InParamSpace: 0=Curve in Volume's ParamSpace, 1=Curve in InSpace\n" +
            " SrfInVolume->Volume \nObject Type 22008\n", StringComparison.Ordinal)).IsTrue();
        await Assert.That(text.EndsWith(" Transform Disp row \n0 : 1 = with NextMap, 0 = without \n" +
            "0 : 1 = with OrientMap, 0 = without \n", StringComparison.Ordinal)).IsTrue();

        var (decoded, domain, count) = LegacySurfaceReader.Read([.. bytes, 0x7e], version, LegacyDatabaseEncoding.Ascii);
        var embedded = (SurfaceInVolume3d)decoded;
        var affine = (AffineVolume)surface.Volume;
        var readMap = (AffineVolume)embedded.Volume;
        await Assert.That(count).IsEqualTo(bytes.Length);
        await Assert.That(domain).IsEqualTo(surface.Domain);
        await Assert.That(embedded.Domain).IsEqualTo(domain);
        await Assert.That(embedded.InputSpace).IsEqualTo(parameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        await Assert.That(readMap.Transform).IsEqualTo(affine.Transform);

        var originalSpline = (BSplineSurface)surface.Source;
        var readSpline = (BSplineSurface)embedded.Source;
        await Assert.That((readSpline.DegreeU, readSpline.DegreeV)).IsEqualTo((originalSpline.DegreeU, originalSpline.DegreeV));
        await Assert.That(readSpline.KnotsU.SequenceEqual(originalSpline.KnotsU)).IsTrue();
        await Assert.That(readSpline.KnotsV.SequenceEqual(originalSpline.KnotsV)).IsTrue();
        await Assert.That(readSpline.ControlPoints.SequenceEqual(originalSpline.ControlPoints)).IsTrue();
        await Assert.That(readSpline.Weights.IsEmpty).IsTrue();

        foreach (var uv in new[] { domain.Min, domain.Midpoint, domain.Max })
        {
            var expected = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            var actual = embedded.EvaluateWithDerivatives(uv.X, uv.Y);
            await Assert.That(actual).IsEqualTo(expected);
        }
        var second = LegacySurfaceWriter.Write(embedded, version, LegacyDatabaseEncoding.Ascii);
        await Assert.That(bytes.AsSpan().SequenceEqual(second)).IsTrue();
    }

    /// <summary>Reads and writes the native mixed flag and exact binary geometry in either byte order.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_preserve_the_mixed_layout_of_a_binary_affine_volume_surface(bool parameters, bool bigEndian)
    {
        var (version, ascii, body) = await ReadArchive(parameters);
        var encoding = bigEndian ? LegacyDatabaseEncoding.BinaryBigEndian : LegacyDatabaseEncoding.BinaryLittleEndian;
        var (expected, flagStart, mapStart) = BuildNativeBinary(body, bigEndian);
        var checksum = (parameters, bigEndian) switch
        {
            (true, false) => "72E79CC1C2614CD139AB2ABF86A318E93A80E2999D06E9D2BE974632648989FA",
            (true, true) => "3A82F5B2336659FBB954ACB90267CEBF81DCA6C479EFA46D85667723D61753B0",
            (false, false) => "DF10A0DB84ED50A6D70762D20B15281C6008D82CA72957C3F08445DB2219D066",
            _ => "C06F92E86C356A9D0113AA55889B3F066660B94BC3DEAB8989C99120DCA8B7D4",
        };
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(expected))).IsEqualTo(checksum);
        var (surface, domain, count) = LegacySurfaceReader.Read([.. expected, 0x7e], version, encoding);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(count).IsEqualTo(expected.Length);
        await Assert.That(domain).IsEqualTo(ascii.Domain);
        await Assert.That(embedded.InputSpace).IsEqualTo(ascii.InputSpace);
        await Assert.That(((AffineVolume)embedded.Volume).Transform).IsEqualTo(((AffineVolume)ascii.Volume).Transform);
        foreach (var uv in new[] { domain.Min, domain.Midpoint, domain.Max })
        {
            var actual = embedded.EvaluateWithDerivatives(uv.X, uv.Y);
            await Assert.That(actual).IsEqualTo(ascii.EvaluateWithDerivatives(uv.X, uv.Y));
        }
        var written = LegacySurfaceWriter.Write(embedded, version, encoding);
        await Assert.That(written.AsSpan().SequenceEqual(expected)).IsTrue();

        await Assert.That(() => LegacySurfaceReader.Read(expected[..(mapStart - 1)], version, encoding))
            .Throws<InvalidDataException>();
        // Without the real line ending, a valid volume header must not be swallowed as part of the text.
        byte[] binarySuffix = [.. expected.AsSpan(0, mapStart - 1), .. expected.AsSpan(mapStart, sizeof(long)),
            (byte)'\n', .. expected.AsSpan(mapStart)];
        await Assert.That(() => LegacySurfaceReader.Read(binarySuffix, version, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacySurfaceReader.Read(expected[..^1], version, encoding))
            .Throws<InvalidDataException>();
        var alternateFlag = (byte[])expected.Clone();
        alternateFlag[flagStart] = (byte)'2';
        var alternate = (SurfaceInVolume3d)LegacySurfaceReader.Read(alternateFlag, version, encoding).Surface;
        await Assert.That(alternate.InputSpace).IsEqualTo(VolumeInputSpace.Parameters);
        var chained = (byte[])expected.Clone();
        chained[^(bigEndian ? 5 : 8)] = 1;
        await Assert.That(() => LegacySurfaceReader.Read(chained, version, encoding)).Throws<InvalidDataException>();

        const ulong modernVersion = 42;
        var modern = LegacySurfaceWriter.Write(embedded, modernVersion, encoding);
        var (_, _, modernCount) = LegacySurfaceReader.Read(modern, modernVersion, encoding);
        await Assert.That(modernCount).IsEqualTo(modern.Length);
        await Assert.That(() => ReadAsBrepFace(modern, modernVersion, encoding)).Throws<NotSupportedException>();
    }

    /// <summary>Reads the archived affine NextMap with its own model-space orientation in either byte order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_read_the_binary_affine_next_map_in_model_space(bool bigEndian)
    {
        var fixture = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_oriented_affine_volume_surfaces.json");
        using var document = JsonDocument.Parse(await File.ReadAllBytesAsync(fixture));
        var row = document.RootElement.GetProperty("cases").EnumerateArray()
            .Single(item => item.GetProperty("name").GetString() == "gen1139").GetProperty("inputs");
        var version = row.GetProperty("version").GetUInt64();
        var body = row.GetProperty("bytes").EnumerateArray().Select(value => value.GetByte()).ToArray();
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body)))
            .IsEqualTo("D7E308A334555D65A4E99B1F9ADEBD8BE2E3482F954A960014707FF21BA8958D");
        var (binary, _, mapStart) = BuildNativeBinary(body, bigEndian);
        var encoding = bigEndian ? LegacyDatabaseEncoding.BinaryBigEndian : LegacyDatabaseEncoding.BinaryLittleEndian;
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(binary))).IsEqualTo(bigEndian
            ? "0F99B8979DDE3D788E97B3E6A9AA2F42D2293D5480E14FFEEEDC1AC063B56057"
            : "753833828BF780D5AE5425FC1A14B9E99B375E116D1A77E6BF792709B7CA1610");

        var (surface, domain, used) = LegacySurfaceReader.Read([.. binary, 0x7e], version, encoding);
        await Assert.That(used).IsEqualTo(binary.Length);
        await Assert.That(domain).IsEqualTo(new Bounds2d(-1.07976368834484, 0, 1.854509294057908, 1));
        await Assert.That(((SurfaceInVolume3d)surface).InputSpace).IsEqualTo(VolumeInputSpace.Parameters);
        var (point, du, dv) = surface.EvaluateWithDerivatives(domain.Min.X, domain.Min.Y);
        // The root output is downstream model-space input, including the archived inverse orientation.
        await Assert.That(point.OffsetFrom(new(14.924534698576068, -12.32973894494313, 2.9088726796891833)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(du.Subtract(new(1.6417482532334606, -2.5595793820282693, 6.3868850232729155)).Length)
            .IsLessThanOrEqualTo(2e-11);
        await Assert.That(dv.Length).IsLessThanOrEqualTo(2e-11);

        const int affineRowsAndType = sizeof(long) + 16 * sizeof(double);
        var nextType = mapStart + affineRowsAndType + sizeof(int);
        var nextNextFlag = nextType + affineRowsAndType;
        var orientationType = nextNextFlag + 2 * sizeof(int);
        const int plainVolumeLength = affineRowsAndType + 2 * sizeof(int);

        // Insert a complete third affine map from the retained downstream orientation.
        byte[] third = [.. binary.AsSpan(0, nextNextFlag), 1, 0, 0, 0,
            .. binary.AsSpan(orientationType, plainVolumeLength), .. binary.AsSpan(nextNextFlag + sizeof(int))];
        await Assert.That(() => LegacySurfaceReader.Read(third, version, encoding)).Throws<NotSupportedException>();

        var nonAffine = (byte[])binary.Clone();
        if (bigEndian)
            BinaryPrimitives.WriteInt64BigEndian(nonAffine.AsSpan(nextType), 22011);
        else
            BinaryPrimitives.WriteInt64LittleEndian(nonAffine.AsSpan(nextType), 22011);
        await Assert.That(() => LegacySurfaceReader.Read(nonAffine, version, encoding)).Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(binary[..^1], version, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacySurfaceWriter.Write(surface, version, encoding)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses charts or placements absent from the plain volume record.</summary>
    [Test]
    public async Task Should_refuse_unrepresentable_plain_volume_surface_variants()
    {
        var (version, surface, _) = await ReadArchive(parameters: true);
        var domain = surface.Domain;
        var cropped = new SurfaceInVolume3d(surface.Source, new(domain.Min.X, domain.Min.Y, domain.Midpoint.X, domain.Max.Y),
            surface.Volume, surface.InputSpace);
        var affine = (AffineVolume)surface.Volume;
        var placed = new SurfaceInVolume3d(surface.Source, domain,
            new AffineVolume(affine.Transform, Frame3d.Identity.Translate(new(1, 0, 0))), surface.InputSpace);

        await Assert.That(() => LegacySurfaceWriter.Write(cropped, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceWriter.Write(placed, version, LegacyDatabaseEncoding.Ascii))
            .Throws<NotSupportedException>();
    }

    private static ISurface3d ReadAsBrepFace(byte[] bytes, ulong version, LegacyDatabaseEncoding encoding)
    {
        var reader = new LegacyDatabaseReader(bytes, encoding);
        return LegacySurfaceReader.ReadBrepSurface(ref reader, version);
    }

    // Reconstruct the pinned writer's binary replay independently of the managed geometry writer.
    private static (byte[] Bytes, int FlagStart, int MapStart) BuildNativeBinary(byte[] archived, bool bigEndian)
    {
        var rows = Encoding.ASCII.GetString(archived).Split('\n');
        var flag = Array.FindIndex(rows, row => row.Contains(" InParamSpace:", StringComparison.Ordinal));
        using var stream = new MemoryStream();
        WriteLong(15218);
        WriteLong(15002);
        foreach (var value in Fields(rows[2]))
            WriteLong(long.Parse(value, CultureInfo.InvariantCulture));
        foreach (var value in Fields(rows[3]))
            WriteShort(short.Parse(value, CultureInfo.InvariantCulture));
        WriteShort(short.Parse(rows[4], CultureInfo.InvariantCulture));
        for (var i = 5; i < flag; i++)
            foreach (var value in Fields(rows[i]))
                WriteReal(value);

        var flagStart = (int)stream.Length;
        stream.Write(Encoding.ASCII.GetBytes(rows[flag] + "\n"));
        var mapStart = (int)stream.Length;
        var volumeRow = flag + 2;
        WriteVolume(ref volumeRow);
        return (stream.ToArray(), flagStart, mapStart);

        void WriteVolume(ref int row)
        {
            WriteLong(long.Parse(Fields(rows[row++])[^1], CultureInfo.InvariantCulture));
            for (var i = 0; i < 4; i++)
                foreach (var value in Fields(rows[row++]).Take(4))
                    WriteReal(value);
            if (WriteStoredFlag(rows[row++]))
                WriteVolume(ref row);
            if (WriteStoredFlag(rows[row++]))
                WriteVolume(ref row);
        }

        bool WriteStoredFlag(string row)
        {
            var set = int.Parse(Fields(row)[0], CultureInfo.InvariantCulture) != 0;
            // WriteBoolean uses host order even when numeric geometry byte swapping is enabled.
            stream.WriteByte(set ? (byte)1 : (byte)0);
            stream.WriteByte(0);
            stream.WriteByte(0);
            stream.WriteByte(0);
            return set;
        }

        static string[] Fields(string row) => row.Split(' ', StringSplitOptions.RemoveEmptyEntries);

        void WriteReal(string value) =>
            WriteLong(BitConverter.DoubleToInt64Bits(double.Parse(value, CultureInfo.InvariantCulture)));

        void WriteLong(long value)
        {
            Span<byte> bytes = stackalloc byte[8];
            if (bigEndian)
                BinaryPrimitives.WriteInt64BigEndian(bytes, value);
            else
                BinaryPrimitives.WriteInt64LittleEndian(bytes, value);
            stream.Write(bytes);
        }

        void WriteShort(short value)
        {
            Span<byte> bytes = stackalloc byte[2];
            if (bigEndian)
                BinaryPrimitives.WriteInt16BigEndian(bytes, value);
            else
                BinaryPrimitives.WriteInt16LittleEndian(bytes, value);
            stream.Write(bytes);
        }
    }

    private static async Task<(ulong Version, SurfaceInVolume3d Surface, byte[] Body)> ReadArchive(bool parameters)
    {
        var (name, checksum) = parameters
            ? ("seed2857/7", "FC1DD7F8E1258C6DE9D405DA00CBBA9AF28DB973810863E505B1286CDF8ED0B4")
            : ("seed2857/18", "AF702C395124D2C758DE06977DF40C5F8930EDD3B5DABF07AB68450A7C957F72");
        var fixture = Path.Combine(AppContext.BaseDirectory, "Reference", "legacy_affine_volume_surfaces.json");
        using var document = JsonDocument.Parse(await File.ReadAllBytesAsync(fixture));
        var row = document.RootElement.EnumerateArray().Single(item => item.GetProperty("name").GetString() == name);
        var version = row.GetProperty("version").GetUInt64();
        var body = System.Convert.FromHexString(row.GetProperty("hex").GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(body))).IsEqualTo(checksum);
        var (surface, _, _) = LegacySurfaceReader.Read([.. "Object Type 15218\n"u8, .. body],
            version, LegacyDatabaseEncoding.Ascii);
        return (version, (SurfaceInVolume3d)surface, body);
    }
}
