// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBrepFaceToleranceTests
{
    private const double BodyZone = 1e-5;
    private const double RaisedFaceZone = 1.25e-4;
    private const double LowerFaceZone = 1e-6;

    /// <summary>Preserves a native face-specific increase and uses the managed fallback for default or floored rows.</summary>
    [Test]
    public async Task Should_preserve_only_the_archived_face_zone_above_the_body_zone()
    {
        var source = await ReadPinnedBox();
        var lines = Encoding.ASCII.GetString(source).Split('\n');
        var row = FirstFaceRow(lines);
        await Assert.That(ParseZone(lines[row])).IsEqualTo(BodyZone);
        SetZone(row, RaisedFaceZone);
        SetZone(row + 2, 0);
        SetZone(row + 4, LowerFaceZone);
        var modified = Encoding.ASCII.GetBytes(string.Join('\n', lines));
        var body = LegacyBrepFileReader.Read(modified, LegacyDatabaseEncoding.Ascii);
        await VerifyManagedZones(body);

        var original = LegacyBrepFileReader.Read(source, LegacyDatabaseEncoding.Ascii);
        await Assert.That(body.Edges.ToArray().Select(edge => edge.Tolerance)
            .SequenceEqual(original.Edges.ToArray().Select(edge => edge.Tolerance))).IsTrue();
        await Assert.That(body.Vertices.ToArray().Select(vertex => vertex.Tolerance)
            .SequenceEqual(original.Vertices.ToArray().Select(vertex => vertex.Tolerance))).IsTrue();

        void SetZone(int line, double value)
        {
            var fields = Fields(lines[line]);
            fields[4] = value.ToString("G17", CultureInfo.InvariantCulture);
            lines[line] = string.Join(' ', fields);
        }
    }

    /// <summary>Writes authored and default face rows with their own values before applying the import floor.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_write_an_authored_face_zone_without_scaling_it(LegacyDatabaseEncoding encoding)
    {
        var original = LegacyBrepFileReader.Read(await ReadPinnedBox(), LegacyDatabaseEncoding.Ascii);
        var record = BrepConverter.ToRecordWithRadialUses(original);
        var faces = record.Faces.SetItem(0, record.Faces[0] with { Tolerance = RaisedFaceZone })
            .SetItem(1, record.Faces[1] with { Tolerance = 0 })
            .SetItem(2, record.Faces[2] with { Tolerance = LowerFaceZone });
        var body = BrepConverter.ToKernel(record with { Faces = faces });
        var output = LegacyBrepFileWriter.Write(body, encoding);
        var zones = encoding == LegacyDatabaseEncoding.Ascii
            ? ReadWrittenAsciiZones(output)
            : ReadWrittenBinaryZones(output, bigEndian: encoding == LegacyDatabaseEncoding.BinaryBigEndian);
        await Assert.That(zones).IsEqualTo((RaisedFaceZone, BodyZone, LowerFaceZone));
        await VerifyManagedZones(LegacyBrepFileReader.Read(output, encoding));
    }

    private static async Task VerifyManagedZones(Brep body)
    {
        await Assert.That(body.Tolerance).IsEqualTo(BodyZone / 2);
        await Assert.That(body.GetFace(new(0)).Tolerance).IsEqualTo(RaisedFaceZone);
        await Assert.That(body.GetFace(new(1)).Tolerance).IsEqualTo(0d);
        await Assert.That(body.GetFace(new(2)).Tolerance).IsEqualTo(0d);
        await Assert.That(body.CheckTopology()).IsEmpty();
    }

    private static async Task<byte[]> ReadPinnedBox()
    {
        var (record, _) = await SolidCoreReference.ReadRecord("legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "box-ascii-file");
        return System.Convert.FromHexString(record.GetString()!);
    }

    private static int FirstFaceRow(string[] lines)
    {
        var heading = Array.FindIndex(lines, line => line.Trim() is "//Face Data" or "// Face Data");
        if (heading < 0)
            throw new InvalidDataException("The fixture has no face data table.");
        return Array.FindIndex(lines, heading + 2, line => !line.TrimStart().StartsWith("//", StringComparison.Ordinal));
    }

    private static (double Raised, double Default, double Lower) ReadWrittenAsciiZones(byte[] bytes)
    {
        var lines = Encoding.ASCII.GetString(bytes).Split('\n');
        var row = FirstFaceRow(lines);
        return (ParseZone(lines[row]), ParseZone(lines[row + 2]), ParseZone(lines[row + 4]));
    }

    private static (double Raised, double Default, double Lower) ReadWrittenBinaryZones(byte[] bytes, bool bigEndian)
    {
        Span<byte> marker = stackalloc byte[sizeof(double)];
        var bits = BitConverter.DoubleToInt64Bits(RaisedFaceZone);
        if (bigEndian)
            BinaryPrimitives.WriteInt64BigEndian(marker, bits);
        else
            BinaryPrimitives.WriteInt64LittleEndian(marker, bits);
        var start = bytes.AsSpan().IndexOf(marker);
        if (start < 0)
            throw new InvalidDataException("The binary face table has no authored zone.");

        // A face row stores three topology longs, four UV coordinates and a zone, three references and one flag.
        const int faceStride = 11 * sizeof(long) + sizeof(int);
        return (ReadZone(start), ReadZone(start + faceStride), ReadZone(start + 2 * faceStride));

        double ReadZone(int offset) => BitConverter.Int64BitsToDouble(bigEndian
            ? BinaryPrimitives.ReadInt64BigEndian(bytes.AsSpan(offset))
            : BinaryPrimitives.ReadInt64LittleEndian(bytes.AsSpan(offset)));
    }

    private static double ParseZone(string line) => double.Parse(Fields(line)[4], CultureInfo.InvariantCulture);

    private static string[] Fields(string line) => line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
}
