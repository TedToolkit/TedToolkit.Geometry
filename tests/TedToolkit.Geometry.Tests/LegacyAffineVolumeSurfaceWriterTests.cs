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
        var (expected, flagStart, mapStart) = BuildNativeBinary(body, version, bigEndian);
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
        var (binary, _, mapStart) = BuildNativeBinary(body, version, bigEndian);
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
        var (threeMaps, _, thirdRead) = LegacySurfaceReader.Read(third, version, encoding);
        await Assert.That(thirdRead).IsEqualTo(third.Length);
        await Assert.That(((SurfaceInVolume3d)threeMaps).Volume.StoredStages.Length).IsEqualTo(3);

        var unknown = (byte[])binary.Clone();
        if (bigEndian)
            BinaryPrimitives.WriteInt64BigEndian(unknown.AsSpan(nextType), 22999);
        else
            BinaryPrimitives.WriteInt64LittleEndian(unknown.AsSpan(nextType), 22999);
        await Assert.That(() => LegacySurfaceReader.Read(unknown, version, encoding)).Throws<NotSupportedException>();
        await Assert.That(() => LegacySurfaceReader.Read(binary[..^1], version, encoding)).Throws<InvalidDataException>();
        await Assert.That(LegacySurfaceWriter.Write(surface, version, encoding).AsSpan().SequenceEqual(binary)).IsTrue();
    }

    /// <summary>Replays native binary framing for both map orders, a rational chart, and an analytic plane.</summary>
    [Test]
    [Arguments(19, false)]
    [Arguments(19, true)]
    [Arguments(22, false)]
    [Arguments(22, true)]
    [Arguments(23, false)]
    [Arguments(23, true)]
    public async Task Should_read_and_write_the_binary_native_volume_chain_and_its_authored_basis(int id, bool bigEndian)
    {
        var sourceDigest = id switch
        {
            19 => "D6608F0107D687A228054FA7074BC4E14E4D407AFBFD45589A11356386AE0539",
            22 => "3AF71F2C6BACB9689CC6EC42ED9455A557ECD6C5798F151DE71EB63BB681727C",
            _ => "5771E33D0A283996EA4F9282ADD8656CD0A92827AC04A67520FD0C46AC122690",
        };
        var (version, ascii, original) = await ReadArchive($"seed2857/{id}", sourceDigest);
        var (bytes, _, mapStart) = BuildNativeBinary(original, version, bigEndian);
        var binaryDigest = (id, bigEndian) switch
        {
            (19, false) => "38F642CD0BD773B732B5B7B8DE5F62CDA086FC4CEAC24EA8C34583FB7EE52258",
            (19, true) => "A7EF8BFB54F1E190B20352DF6FBC863C8797609365220B35C6B65905B1EA9EDE",
            (22, false) => "E7691870EC17C0CCF912DAE707757DE2E44D793B4C65D7C073DB39CCD93791AE",
            (22, true) => "B34E10F1CF426900C6DE134705F4DCAAB3893416364782FDD39E34FA30BE2F3E",
            (23, false) => "2945746066D1CB32CBB7BAC6010BF939F66A024CD98957F82541207F3A659B82",
            _ => "25813B08849899E48A7E9DE07D496AD165AB16D96651899C20F405C1F07DF445",
        };
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(binaryDigest);
        var encoding = bigEndian ? LegacyDatabaseEncoding.BinaryBigEndian : LegacyDatabaseEncoding.BinaryLittleEndian;
        var (surface, domain, consumed) = LegacySurfaceReader.Read([.. bytes, 0x7e], version, encoding);
        var embedded = (SurfaceInVolume3d)surface;
        await Assert.That(consumed).IsEqualTo(bytes.Length);
        await Assert.That(domain).IsEqualTo(ascii.Domain);
        await Assert.That(embedded.InputSpace).IsEqualTo(id == 22 ? VolumeInputSpace.Parameters : VolumeInputSpace.Model);
        await Assert.That(embedded.Source.GetType()).IsEqualTo(ascii.Source.GetType());
        if (id == 19)
        {
            var basis = (BSplineSurface)embedded.Source;
            await Assert.That(basis.Weights.IsEmpty).IsFalse();
            await Assert.That(basis.Weights.SequenceEqual(((BSplineSurface)ascii.Source).Weights)).IsTrue();
        }
        else if (id == 23)
            await Assert.That(embedded.Source is PlanarSurface3d && domain == new Bounds2d(-1234567, -1234567, 1234567, 1234567))
                .IsTrue();

        var stages = embedded.Volume.StoredStages.ToArray();
        var asciiStages = ascii.Volume.StoredStages.ToArray();
        await Assert.That(stages.Select(stage => (stage.Map.GetType(), stage.Orientation))
            .SequenceEqual(asciiStages.Select(stage => (stage.Map.GetType(), stage.Orientation)))).IsTrue();
        await Assert.That(stages.Length).IsEqualTo(id == 23 ? 3 : 2);
        await Assert.That(stages.Any(stage => stage.Orientation.HasValue)).IsTrue();
        var uv = id == 23 ? new Point2d(.25, -.75) : domain.Min;
        var actual = embedded.EvaluateWithDerivatives(uv.X, uv.Y);
        await Assert.That(actual).IsEqualTo(ascii.EvaluateWithDerivatives(uv.X, uv.Y));
        if (id == 19)
            await Assert.That(actual.Point.OffsetFrom(new(27.623656564941953, 33.80359509892448, 37.71423952355024)).Length)
                .IsLessThanOrEqualTo(2e-10);
        if (id == 23)
            await Assert.That(actual.Point.OffsetFrom(new(11.040362995515359, -.2791703533440768, 5.086982165982004)).Length)
                .IsLessThanOrEqualTo(2e-9);

        // The writer's established surface-form classifications are 9 for spline bases and 0 for stored plane caches.
        var (expectedOutput, _, _) = BuildNativeBinary(original, version, bigEndian, useCanonicalForm: true);
        var written = LegacySurfaceWriter.Write(embedded, version, encoding);
        await Assert.That(written.AsSpan().SequenceEqual(expectedOutput)).IsTrue();
        var firstPayload = stages[0].Map is AffineVolume ? 16 * sizeof(double) : 2 * sizeof(double);
        await Assert.That(written.AsSpan(mapStart + sizeof(long) + firstPayload, sizeof(int)).SequenceEqual(new byte[] { 1, 0, 0, 0 }))
            .IsTrue();
        await Assert.That(() => LegacySurfaceReader.Read(bytes[..^1], version, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => ReadAsBrepFace(bytes, version, encoding)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses a chart rectangle cropped away from its stored spline basis.</summary>
    [Test]
    public async Task Should_refuse_a_cropped_volume_surface_basis()
    {
        var (version, surface, _) = await ReadArchive(parameters: true);
        var domain = surface.Domain;
        var cropped = new SurfaceInVolume3d(surface.Source, new(domain.Min.X, domain.Min.Y, domain.Midpoint.X, domain.Max.Y),
            surface.Volume, surface.InputSpace);
        foreach (var encoding in Enum.GetValues<LegacyDatabaseEncoding>())
            await Assert.That(() => LegacySurfaceWriter.Write(cropped, version, encoding)).Throws<NotSupportedException>();
    }

    private static ISurface3d ReadAsBrepFace(byte[] bytes, ulong version, LegacyDatabaseEncoding encoding)
    {
        var reader = new LegacyDatabaseReader(bytes, encoding);
        return LegacySurfaceReader.ReadBrepSurface(ref reader, version);
    }

    // Reconstruct the pinned writer's binary replay independently of the managed geometry writer.
    private static (byte[] Bytes, int FlagStart, int MapStart) BuildNativeBinary(byte[] archived, ulong version,
        bool bigEndian, bool useCanonicalForm = false)
    {
        var rows = Encoding.ASCII.GetString(archived).Split('\n');
        var flag = Array.FindIndex(rows, row => row.Contains(" InParamSpace:", StringComparison.Ordinal));
        using var stream = new MemoryStream();
        WriteLong(15218);
        var basisType = long.Parse(Fields(rows[1])[^1], CultureInfo.InvariantCulture);
        var surfaceRow = 2;
        WriteLong(basisType);
        if (basisType == 15011)
        {
            // The native plane writes fifteen doubles, then its held spline without a type header.
            foreach (var count in new[] { 3, 3, 3, 4, 2 })
                foreach (var value in Fields(rows[surfaceRow++]).Take(count))
                    WriteReal(value);
        }
        foreach (var value in Fields(rows[surfaceRow++]))
            WriteLong(long.Parse(value, CultureInfo.InvariantCulture));
        foreach (var value in Fields(rows[surfaceRow++]))
            WriteShort(short.Parse(value, CultureInfo.InvariantCulture));
        WriteShort(short.Parse(rows[surfaceRow++], CultureInfo.InvariantCulture));
        if (version > 32)
        {
            WriteLong(long.Parse(Fields(rows[surfaceRow++])[0], CultureInfo.InvariantCulture));
            var form = long.Parse(Fields(rows[surfaceRow++])[0], CultureInfo.InvariantCulture);
            var canonicalForm = basisType == 15011 ? 0 : 9;
            WriteLong(useCanonicalForm ? canonicalForm : form);
        }
        for (var i = surfaceRow; i < flag; i++)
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
            var type = long.Parse(Fields(rows[row++])[^1], CultureInfo.InvariantCulture);
            WriteLong(type);
            if (type == 22008)
            {
                for (var i = 0; i < 4; i++)
                    foreach (var value in Fields(rows[row++]).Take(4))
                        WriteReal(value);
            }
            else
            {
                for (var i = 0; i < 2; i++)
                {
                    var value = rows[row++];
                    WriteReal(value[..value.IndexOfAny(['B', 'T', 'U'])]);
                }
            }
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
        return await ReadArchive(name, checksum);
    }

    private static async Task<(ulong Version, SurfaceInVolume3d Surface, byte[] Body)> ReadArchive(string name, string checksum)
    {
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
