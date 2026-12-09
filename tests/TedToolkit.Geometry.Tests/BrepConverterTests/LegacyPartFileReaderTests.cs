using System.Buffers.Binary;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class LegacyPartFileReaderTests
{
    private const string Header = "//[Output Summary]\n";
    private const string NativeEmptyPart = Header + "//   (1) 32000000 Curves\n//   (2) 0 Surfaces\n" +
        "//   (3) 2 Boolean Tree Nodes\n//   (4) 0 Breps\n\n// Boolean Trees\n7\n-3\n\n\n\n0 // Total number of attributes\n";

    /// <summary>Verifies version decoding and the original signed order on the pinned empty-part input.</summary>
    [Test]
    public async Task Should_read_the_pinned_node_only_part()
    {
        var result = LegacyPartFileReader.ReadAscii(Encoding.ASCII.GetBytes(NativeEmptyPart));
        await Assert.That(result.Version).IsEqualTo(32UL);
        await Assert.That(result.HealerVersion).IsEqualTo(0UL);
        await Assert.That(result.Curves.IsEmpty && result.Surfaces.IsEmpty).IsTrue();
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(new long[] { 7, -3 })).IsTrue();
        await Assert.That(result.Body).IsNull();
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
    }

    /// <summary>Preserves v32 spline clocks, curve-owned attributes and original payloads without attached bodies.</summary>
    [Test]
    public async Task Should_read_version_32_ascii_standalone_spline_assets()
    {
        const string key = "spline-poly-v32-ascii";
        var captured = await SolidCoreReference.ReadObservations("legacy_curve", "TEDTOOLKIT_LEGACY_CURVE_REFERENCE");
        var original = Encoding.ASCII.GetString(Array.ConvertAll(captured[$"data-{key}"], value => checked((byte)value)));
        var first = original.Replace("Object Type 14033\nCurve Dim 3\n", "Curve Type 14033\n", StringComparison.Ordinal) +
            "5 0 1 2 3 1\n";
        const string second = "Curve Type 14033\n1\n1\n0\n3\n-12 0 0\n12 0 0\n0\n0\n24\n24\n2 3 2\n";
        const string prefix = Header +
            "//   (1) 32000002 Curves\n//   (2) 0 Surfaces\n//   (3) 0 Boolean Tree Nodes\n//   (4) 0 Breps\n";
        const string divider = "\n// Boolean Trees\n\n\n";
        const string footer = "###\n4 // Total number of attributes\n" +
            "\nAttribute #0\n9511 0 0 0 0\n\nAttribute #1\n9506 0 1 0 8\n-7\n3d BsCrv\n" +
            "\nAttribute #2\n100 0 0 3 0\n.125 .5 .875\n\nAttribute #3\n9503 0 1 0 0\n-11\n";
        byte[] MakePart(string curve, string attributes) =>
            Encoding.ASCII.GetBytes(prefix + "\n[Curve #0]\n" + curve + "\n[Curve #1]\n" + second + divider + attributes);

        var bytes = MakePart(first, footer);
        var result = LegacyPartFileReader.ReadAscii(bytes);
        await Assert.That(result.Version).IsEqualTo(32UL);
        await Assert.That(result.Bodies.IsEmpty && result.Surfaces.IsEmpty && result.BooleanTreeNodes.IsEmpty).IsTrue();
        await Assert.That(result.CurveAssets.Length).IsEqualTo(2);
        var a = result.CurveAssets[0];
        var b = result.CurveAssets[1];
        await Assert.That((a.Dimension, b.Dimension)).IsEqualTo((3, 3));
        await Assert.That(ReferenceEquals(a.Curve, result.Curves[0]) && ReferenceEquals(b.Curve, result.Curves[1])).IsTrue();
        var oracle = captured[key];
        await Assert.That((a.Curve.DomainStart, a.Curve.DomainEnd)).IsEqualTo((oracle[4], oracle[5]));
        await Assert.That(a.Curve.Evaluate(oracle[7]).OffsetFrom(new(oracle[8], oracle[9], oracle[10])).Length)
            .IsLessThanOrEqualTo(5e-11);
        await Assert.That((b.Curve.DomainStart, b.Curve.DomainEnd)).IsEqualTo((0d, 24d));
        await Assert.That(b.Curve.Evaluate(12)).IsEqualTo(default(Point3d));
        await Assert.That(a.Attributes.Select(attribute => (attribute.AttributeIndex, attribute.Id, attribute.Behavior))
            .SequenceEqual(new[] { (0, 9511UL, 0L), (1, 9506UL, 0L), (2, 100UL, 0L), (3, 9503UL, 0L), (1, 9506UL, 0L) })).IsTrue();
        await Assert.That(a.Attributes[0].Integers.IsEmpty && a.Attributes[0].Reals.IsEmpty && a.Attributes[0].Characters.IsEmpty).IsTrue();
        await Assert.That(a.Attributes[1].Integers.SequenceEqual(new[] { -7L })).IsTrue();
        await Assert.That(a.Attributes[2].Reals.SequenceEqual(new[] { .125, .5, .875 })).IsTrue();
        await Assert.That(a.Attributes[3].Integers.SequenceEqual(new[] { -11L })).IsTrue();
        await Assert.That(a.Attributes[4]).IsEqualTo(a.Attributes[1]);
        await Assert.That(b.Attributes.SequenceEqual(new[] { a.Attributes[3], a.Attributes[2] })).IsTrue();

        Array.Clear(bytes);
        await Assert.That(a.Payload.SequenceEqual(Encoding.ASCII.GetBytes(first))).IsTrue();
        await Assert.That(b.Payload.SequenceEqual(Encoding.ASCII.GetBytes(second))).IsTrue();
        await Assert.That(a.Attributes[1].Characters.AsSpan().SequenceEqual("3d BsCrv"u8)).IsTrue();
        await Assert.That(result.AttributeTablePayload.SequenceEqual(Encoding.ASCII.GetBytes(footer))).IsTrue();

        var missingSlot = MakePart(first.Replace("5 0 1 2 3 1\n", "5 0 1 2 4 1\n", StringComparison.Ordinal), footer);
        var invalidBytes = MakePart(first, footer.Replace("3d BsCrv\n", "3d BsCrvs\n", StringComparison.Ordinal));
        var unsupportedKind = MakePart(first, footer.Replace("9503 0 1 0 0", "9502 0 1 0 0", StringComparison.Ordinal));
        var unsupportedCurve = MakePart(first.Replace("Curve Type 14033", "Curve Type 14032", StringComparison.Ordinal), footer);
        await Assert.That(() => LegacyPartFileReader.ReadAscii(missingSlot)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(invalidBytes)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(unsupportedKind)).Throws<NotSupportedException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(unsupportedCurve)).Throws<NotSupportedException>();
    }

    /// <summary>Retains typed curve dimensions and original ASCII records for geometrically identical standalone curves.</summary>
    [Test]
    [Arguments(36UL)]
    [Arguments(42UL)]
    public async Task Should_retain_modern_ascii_curve_dimensions_and_payloads(ulong version)
    {
        const string line = "Object Type 14010\r\nCurve Dim 2\r\n0 -5 0\r\n0 1 0\r\n0 1\r\n8\r\n0\r\n" +
            "1\r\n1\r\n0\r\n2\r\n1\r\n0\r\n0 -5\r\n0 3\r\n2\r\n2\r\n10\r\n10\r\n0 // Curve attributes\r\n";
        var coincident = new BSplineCurve(1, [new(0, -5, 0), new(0, 3, 0)], [2, 2, 10, 10]);
        var spline = Encoding.ASCII.GetString(LegacyCurveWriter.Write(coincident, version, LegacyDatabaseEncoding.Ascii)) +
            "0 // Curve attributes\n";
        var prefix = Header + FormattableString.Invariant($"//   (1) {version * 1_000_000 + 2} Curves\n") +
            "//   (2) 0 Surfaces\n//   (3) 0 Boolean Tree Nodes\n//   (4) 0 Breps\n";
        byte[] MakePart(string first) => Encoding.ASCII.GetBytes(prefix +
            "\n[Curve #0]\n" + first + "\n[Curve #1]\n" + spline + "\n// Boolean Trees\n\n\n\n0 // Total number of attributes\n");

        var bytes = MakePart(line);
        var part = LegacyPartFileReader.ReadAscii(bytes);
        await Assert.That(part.Version).IsEqualTo(version);
        await Assert.That(part.Curves.Length).IsEqualTo(2);
        await Assert.That(part.CurveAssets.Length).IsEqualTo(2);
        var (a, b) = (part.CurveAssets[0], part.CurveAssets[1]);
        await Assert.That((a.Dimension, b.Dimension)).IsEqualTo((2, 3));
        await Assert.That(ReferenceEquals(a.Curve, part.Curves[0]) && ReferenceEquals(b.Curve, part.Curves[1])).IsTrue();
        foreach (var curve in part.Curves)
        {
            await Assert.That((curve.DomainStart, curve.DomainEnd)).IsEqualTo((2d, 10d));
            await Assert.That(curve.Evaluate(6)).IsEqualTo(new Point3d(0, -1, 0));
        }
        await Assert.That(a.Attributes.IsEmpty && b.Attributes.IsEmpty && part.AttributeTablePayload.IsEmpty).IsTrue();

        Array.Clear(bytes);
        await Assert.That(a.Payload.SequenceEqual(Encoding.ASCII.GetBytes(line))).IsTrue();
        await Assert.That(b.Payload.SequenceEqual(Encoding.ASCII.GetBytes(spline))).IsTrue();

        var attributedLine = MakePart(line.Replace("0 // Curve attributes", "1 0 // Curve attributes", StringComparison.Ordinal));
        await Assert.That(() => LegacyPartFileReader.ReadAscii(attributedLine)).Throws<NotSupportedException>();
    }

    /// <summary>Retains typed standalone surface payloads in file order with the original UV geometry.</summary>
    [Test]
    public async Task Should_retain_modern_ascii_surface_assets()
    {
        var native = await SolidCoreReference.ReadObservations("legacy_surface", "TEDTOOLKIT_LEGACY_SURFACE_REFERENCE");
        string[] names = ["plane-ascii-v36", "power-polynomial-ascii"];
        var payloads = names.Select(name => Array.ConvertAll(native[$"data-{name}"], value => checked((byte)value)))
            .Select(record => Encoding.ASCII.GetString(record) + "0 // Surface attributes\r\n").ToArray();
        const string prefix = Header +
            "//   (1) 36000000 Curves\n//   (2) 7000002 Surfaces\n//   (3) 0 Boolean Tree Nodes\n//   (4) 0 Breps\n";
        byte[] MakePart(string first) => Encoding.ASCII.GetBytes(prefix + "\n[Surface #0]\n" + first +
            "\n[Surface #1]\n" + payloads[1] + "\n// Boolean Trees\n\n\n\n0 // Total number of attributes\n");

        var bytes = MakePart(payloads[0]);
        var result = LegacyPartFileReader.ReadAscii(bytes);
        await Assert.That(result.Surfaces.Length).IsEqualTo(payloads.Length);
        await Assert.That(result.SurfaceAssets.Length).IsEqualTo(payloads.Length);
        await Assert.That(result.CurveAssets.IsEmpty && result.Bodies.IsEmpty && result.AttributeTablePayload.IsEmpty).IsTrue();
        Array.Clear(bytes);
        for (var i = 0; i < names.Length; i++)
        {
            var asset = result.SurfaceAssets[i];
            var oracle = native[names[i]];
            await Assert.That(ReferenceEquals(asset.Surface, result.Surfaces[i].Surface)).IsTrue();
            await Assert.That(asset.Domain).IsEqualTo(result.Surfaces[i].Domain);
            await Assert.That(asset.Domain).IsEqualTo(new Bounds2d(oracle[4], oracle[5], oracle[6], oracle[7]));
            await Assert.That(asset.Payload.SequenceEqual(Encoding.ASCII.GetBytes(payloads[i]))).IsTrue();
            var point = asset.Surface.Evaluate(oracle[9], oracle[10]);
            await Assert.That(point.OffsetFrom(new(oracle[11], oracle[12], oracle[13])).Length)
                .IsLessThanOrEqualTo(5e-11);
        }

        var authored = MakePart(payloads[0].Replace("0 // Surface attributes", "1 0 // Surface attributes",
            StringComparison.Ordinal));
        await Assert.That(() => LegacyPartFileReader.ReadAscii(authored)).Throws<NotSupportedException>();
    }

    /// <summary>Verifies a non-unit spatial clock and a plane's original parameter rectangle.</summary>
    [Test]
    public async Task Should_retain_the_geometry_clocks_and_healer_version()
    {
        const ulong version = 36;
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var spline = new BSplineCurve(1, [new(2, 3, 4), new(9, 3, 4)], [2, 2, 5, 5]);
        var bounds = new Bounds2d(2, -4, 5, -1);
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(0, 3, 0));
        var curveBytes = LegacyCurveWriter.Write(spline, version, ascii);
        var surfaceBytes = LegacySurfaceWriter.Write(plane, bounds, version, ascii);
        var text = Header +
            "//   (1) 36000001 Curves\n//   (2) 7000001 Surfaces\n//   (3) 1 Boolean Tree Nodes\n//   (4) 0 Breps\n" +
            "\n[Curve #0]\n" + Encoding.ASCII.GetString(curveBytes) + "0 // Curve attributes\n" +
            "\n[Surface #0]\n" + Encoding.ASCII.GetString(surfaceBytes) + "0 // Surface attributes\n" +
            "\n// Boolean Trees\n-9\n\n\n\n0 // Total number of attributes\n";

        var result = LegacyPartFileReader.ReadAscii(Encoding.ASCII.GetBytes(text));
        await Assert.That(result.Version).IsEqualTo(version);
        await Assert.That(result.HealerVersion).IsEqualTo(7UL);
        await Assert.That(result.BooleanTreeNodes.Single()).IsEqualTo(-9L);
        var curve = result.Curves.Single();
        await Assert.That(curve.DomainStart).IsEqualTo(2d);
        await Assert.That(curve.DomainEnd).IsEqualTo(5d);
        await Assert.That(curve.Evaluate(3.5)).IsEqualTo(new Point3d(5.5, 3, 4));
        var (surface, domain) = result.Surfaces.Single();
        await Assert.That(domain).IsEqualTo(bounds);
        await Assert.That(surface.Evaluate(3, -2)).IsEqualTo(new Point3d(7, -4, 3));
    }

    /// <summary>Verifies that a truncated counted tree or an oversized body table causes a refusal.</summary>
    [Test]
    public async Task Should_refuse_impossible_or_truncated_part_counts()
    {
        var truncated = Encoding.ASCII.GetBytes(NativeEmptyPart.Replace(
            "2 Boolean Tree Nodes\n//   (4) 0 Breps\n\n// Boolean Trees\n7\n-3\n\n\n\n0 // Total number of attributes\n",
            "4 Boolean Tree Nodes\n//   (4) 0 Breps\n\n// Boolean Trees\n7\n-3", StringComparison.Ordinal));
        var oversized = Encoding.ASCII.GetBytes(NativeEmptyPart.Replace("0 Breps", "100001 Breps", StringComparison.Ordinal));
        await Assert.That(() => LegacyPartFileReader.ReadAscii(truncated)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(oversized)).Throws<InvalidDataException>();
    }

    /// <summary>Verifies binary envelope framing around unchanged native curve and surface records in both byte orders.</summary>
    [Test]
    [Arguments(true, "spline-rational-v36-le", "positive-rational-le-v36")]
    [Arguments(false, "spline-signed-v36-be", "plane-cached-domain-be")]
    public async Task Should_read_native_geometry_records_in_a_binary_part(bool littleEndian, string curveName, string surfaceName)
    {
        var curves = await SolidCoreReference.ReadObservations("legacy_curve", "TEDTOOLKIT_LEGACY_CURVE_REFERENCE");
        var surfaces = await SolidCoreReference.ReadObservations("legacy_surface", "TEDTOOLKIT_LEGACY_SURFACE_REFERENCE");
        var curveBytes = Array.ConvertAll(curves[$"data-{curveName}"], value => checked((byte)value));
        var surfaceBytes = Array.ConvertAll(surfaces[$"data-{surfaceName}"], value => checked((byte)value));
        var curveOracle = curves[curveName];
        var surfaceOracle = surfaces[surfaceName];
        var encoding = littleEndian ? LegacyDatabaseEncoding.BinaryLittleEndian : LegacyDatabaseEncoding.BinaryBigEndian;
        await Assert.That((int)curveOracle[0]).IsEqualTo((int)encoding);
        await Assert.That((int)surfaceOracle[0]).IsEqualTo((int)encoding);
        await Assert.That(curveBytes.Length).IsEqualTo((int)curveOracle[3]);
        await Assert.That(surfaceBytes.Length).IsEqualTo((int)surfaceOracle[3]);
        long[] signedNodes = [long.MinValue, 7, -3, long.MaxValue];
        byte[] part = [.. BinaryWords(littleEndian, 36000001, 7000001, signedNodes.Length, 0), .. curveBytes,
            .. BinaryWords(littleEndian, 0), .. surfaceBytes, .. BinaryWords(littleEndian, 0),
            .. BinaryWords(littleEndian, signedNodes), .. BinaryWords(littleEndian, 0)];
        var result = LegacyPartFileReader.ReadBinary(part, encoding);

        await Assert.That(result.Version).IsEqualTo(36UL);
        await Assert.That(result.HealerVersion).IsEqualTo(7UL);
        await Assert.That(result.CurveAssets.IsEmpty && result.SurfaceAssets.IsEmpty).IsTrue();
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(signedNodes)).IsTrue();
        var curve = result.Curves.Single();
        await Assert.That(curve.DomainStart).IsEqualTo(curveOracle[4]);
        await Assert.That(curve.DomainEnd).IsEqualTo(curveOracle[5]);
        var curvePoint = curve.Evaluate(curveOracle[7]);
        await Assert.That(curvePoint.OffsetFrom(new(curveOracle[8], curveOracle[9], curveOracle[10])).Length)
            .IsLessThanOrEqualTo(5e-11);
        var (surface, domain) = result.Surfaces.Single();
        await Assert.That(domain).IsEqualTo(new Bounds2d(surfaceOracle[4], surfaceOracle[5], surfaceOracle[6], surfaceOracle[7]));
        var surfacePoint = surface.Evaluate(surfaceOracle[9], surfaceOracle[10]);
        await Assert.That(surfacePoint.OffsetFrom(new(surfaceOracle[11], surfaceOracle[12], surfaceOracle[13])).Length)
            .IsLessThanOrEqualTo(5e-11);

        var otherOrder = littleEndian ? LegacyDatabaseEncoding.BinaryBigEndian : LegacyDatabaseEncoding.BinaryLittleEndian;
        await Assert.That(() => LegacyPartFileReader.ReadBinary(part, otherOrder)).Throws<InvalidDataException>();
        var curveAttributeOffset = 4 * sizeof(long) + curveBytes.Length;
        var shortCurve = part[..(curveAttributeOffset - 1)];
        var missingCurveAttributes = part[..curveAttributeOffset];
        await Assert.That(() => LegacyPartFileReader.ReadBinary(shortCurve, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(missingCurveAttributes, encoding)).Throws<InvalidDataException>();
        BinaryWords(littleEndian, 1).CopyTo(part, curveAttributeOffset);
        await Assert.That(() => LegacyPartFileReader.ReadBinary(part, encoding)).Throws<NotSupportedException>();
    }

    /// <summary>Verifies the absence of a version-30 attribute footer and requires complete newer framing.</summary>
    [Test]
    public async Task Should_require_the_binary_part_framing_for_its_version()
    {
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryLittleEndian;
        var version30 = BinaryWords(true, 0, 0, 2, 0, long.MinValue, -3);
        var result = LegacyPartFileReader.ReadBinary(version30, encoding);
        await Assert.That(result.Version).IsEqualTo(30UL);
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(new long[] { long.MinValue, -3 })).IsTrue();
        await Assert.That(result.Curves.IsEmpty && result.Surfaces.IsEmpty).IsTrue();

        var shortHeader = version30[..(4 * sizeof(long) - 1)];
        var shortNodes = version30[..^1];
        var noFooter = BinaryWords(true, 32000000, 0, 2, 0, 7, -3);
        byte[] trailingByte = [.. BinaryWords(true, 32000000, 0, 0, 0, 0), 0];
        await Assert.That(() => LegacyPartFileReader.ReadBinary(shortHeader, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(shortNodes, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(noFooter, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(trailingByte, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(version30, LegacyDatabaseEncoding.Ascii)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Verifies that binary attributes, unsupported body versions, and missing body data cause refusal before any result is returned.</summary>
    [Test]
    public async Task Should_refuse_binary_part_attributes_and_out_of_scope_brep_models()
    {
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryBigEndian;
        var body = BinaryWords(false, 33000000, 0, 0, 1, 0);
        var missingVersion31Body = BinaryWords(false, 31000000, 0, 0, 1, 0);
        var missingVersion32Body = BinaryWords(false, 32000000, 0, 0, 1, 0);
        var missingVersion30Bodies = BinaryWords(false, 0, 0, 0, 2);
        var oversized = BinaryWords(false, 32000000, 0, 0, 100001, 0);
        var attributes = BinaryWords(false, 32000000, 0, 0, 0, 1, 0);
        await Assert.That(() => LegacyPartFileReader.ReadBinary(body, encoding)).Throws<NotSupportedException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(missingVersion31Body, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(missingVersion32Body, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(missingVersion30Bodies, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(oversized, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(attributes, encoding)).Throws<NotSupportedException>();
    }

    /// <summary>Retains the original version-30 box bytes, color, strict topology and native measures.</summary>
    [Test]
    public async Task Should_read_one_version_30_ascii_body_with_its_original_payload()
    {
        var (payload, observations) = await ReadOldBox();
        var prefix = AsciiBodyPrefix(30000000, 1);
        byte[] part = [.. prefix, .. payload, .. " \r\n"u8];
        var result = LegacyPartFileReader.ReadAscii(part);
        await Assert.That(result.Version).IsEqualTo(30UL);
        await Assert.That(result.HealerVersion).IsEqualTo(0UL);
        await Assert.That(result.Curves.IsEmpty && result.Surfaces.IsEmpty).IsTrue();
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(new long[] { 7, -3 })).IsTrue();
        await Assert.That(result.Body).IsNotNull();

        var body = result.Body!;
        await Assert.That(ReferenceEquals(result.Bodies.Single(), body)).IsTrue();
        await Assert.That(body.Encoding).IsEqualTo(LegacyDatabaseEncoding.Ascii);
        await Assert.That(body.Color).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(body.Payload.SequenceEqual(payload)).IsTrue();
        part[prefix.Length] = 0;
        await Assert.That(body.Payload.SequenceEqual(payload)).IsTrue();
        await Assert.That(body.Geometry.CheckTopology()).IsEmpty();
        await Assert.That(body.Geometry.IsManifoldSolid).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(body.Geometry);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var standalone = LegacyBrepFileReader.Read(body.Payload.AsSpan(), LegacyDatabaseEncoding.Ascii);
        var standaloneRecord = BrepConverter.ToRecordWithRadialUses(standalone);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(standaloneRecord));

        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.CheckTopology()).IsEmpty();
        await Assert.That(rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((rebuilt.Vertices.Length, rebuilt.Edges.Length, rebuilt.Faces.Length))
            .IsEqualTo(((int)observations[2], (int)observations[3], (int)observations[4]));
        await Assert.That(rebuilt.GetVolume(relativeTolerance: 1e-9)).IsEqualTo(observations[0]).Within(1e-8);
        await Assert.That(rebuilt.GetSurfaceArea(relativeTolerance: 1e-9)).IsEqualTo(observations[1]).Within(1e-8);
    }

    /// <summary>Replays the archived native old box as a version-30 little-endian part body.</summary>
    [Test]
    public async Task Should_read_one_version_30_little_endian_body_with_its_original_payload()
    {
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryLittleEndian;
        const string archiveSha = "0A88AB6F05B9A34AE1339F045EF9C927502D605A2C8CAEFD84B4132ED169053B";
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "old-31-binary-file");
        var expected = observations["old-31-binary"];
        var archive = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive))).IsEqualTo(archiveSha);
        var header = LegacyBrepFileHeader.Read(archive, encoding);
        await Assert.That((header.Version, header.BodyOffset)).IsEqualTo((31UL, 9));

        // The v31 standalone body has no attribute words and still uses the v30 binary table layout.
        var payload = archive[header.BodyOffset..];
        var prefix = BinaryWords(true, 30_000_000, 0, 2, 1, long.MinValue, -3);
        byte[] part = [.. prefix, .. payload];
        var result = LegacyPartFileReader.ReadBinary(part, encoding);
        await Assert.That(result.Version).IsEqualTo(30UL);
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(new long[] { long.MinValue, -3 })).IsTrue();
        await Assert.That(result.Body).IsNotNull();
        var body = result.Body!;
        await Assert.That(body.Encoding).IsEqualTo(encoding);
        await Assert.That(body.Color).IsEqualTo(new Vector3d(1, 0, 0));
        part[prefix.Length] ^= 1;
        await Assert.That(body.Payload.SequenceEqual(payload)).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(body.Geometry);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var standalone = BrepConverter.ToRecordWithRadialUses(LegacyBrepFileReader.Read(archive, encoding));
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(standalone));
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((rebuilt.Vertices.Length, rebuilt.Edges.Length, rebuilt.Faces.Length))
            .IsEqualTo(((int)expected[2], (int)expected[3], (int)expected[4]));
        await Assert.That(rebuilt.GetVolume(relativeTolerance: 1e-9)).IsEqualTo(expected[0]).Within(1e-8);
        await Assert.That(rebuilt.GetSurfaceArea(relativeTolerance: 1e-9)).IsEqualTo(expected[1]).Within(1e-8);

        byte[] truncated = [.. prefix, .. payload[..^1]];
        byte[] trailing = [.. prefix, .. payload, 0];
        await Assert.That(() => LegacyPartFileReader.ReadBinary(truncated, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(trailing, encoding)).Throws<InvalidDataException>();
    }

    /// <summary>Preserves the byte order, bounds and original RGB of a big-endian version-30 point body.</summary>
    [Test]
    public async Task Should_read_a_big_endian_point_body_with_its_original_payload()
    {
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryBigEndian;
        // The v30 binary body starts with RGB, zone, two zero 32-bit flags, and the region range.
        var properties = BinaryWords(false, Bits(.125), Bits(.5), Bits(.875), Bits(1e-5), 0, 1, 0);
        byte[] region = [.. BinaryWords(false, 1, 0), 0, 0, 0, 1];
        var shell = BinaryWords(false, 1, 2, 0);
        var emptyTopologySections = BinaryWords(false, 0, 0, 0, 0, 0, 0, 0); // Composite faces through edges.
        var vertexAndEmptyGeometry = BinaryWords(false, 1, Bits(1e-5), Bits(2), Bits(-3), Bits(4), 0, 0, 0);
        byte[] payload = [.. properties, .. region, .. shell, .. emptyTopologySections, .. vertexAndEmptyGeometry];
        byte[] part = [.. BinaryWords(false, 0, 0, 1, 1, -2), .. payload];
        var result = LegacyPartFileReader.ReadBinary(part, encoding);
        await Assert.That(result.Version).IsEqualTo(30UL);
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(new long[] { -2 })).IsTrue();
        await Assert.That(result.Body).IsNotNull();
        var body = result.Body!;
        await Assert.That(body.Encoding).IsEqualTo(encoding);
        await Assert.That(body.Color).IsEqualTo(new Vector3d(.125, .5, .875));
        await Assert.That(body.Payload.SequenceEqual(payload)).IsTrue();
        await Assert.That(body.Geometry.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((body.Geometry.Shells.Length, body.Geometry.Vertices.Length)).IsEqualTo((1, 1));
        await Assert.That(body.Geometry.GetShell(new(0)).Vertex?.Index).IsEqualTo(0);
        await Assert.That(body.Geometry.GetVertex(new(0)).Point).IsEqualTo(new Point3d(2, -3, 4));

        static long Bits(double value) => BitConverter.DoubleToInt64Bits(value);
    }

    /// <summary>Verifies the ASCII body-version limit, short payload refusal, and end-of-part validation.</summary>
    [Test]
    public async Task Should_refuse_body_versions_or_framing_outside_the_ascii_subset()
    {
        var (payload, _) = await ReadOldBox();
        var prefix = AsciiBodyPrefix(30000000, 1);
        byte[] newer = [.. AsciiBodyPrefix(33000000, 1), .. payload];
        byte[] missingSecond = [.. AsciiBodyPrefix(30000000, 2), .. payload];
        byte[] truncated = [.. prefix, .. payload[..^4]];
        byte[] trailing = [.. prefix, .. payload, .. "stray"u8];

        await Assert.That(() => LegacyPartFileReader.ReadAscii(newer)).Throws<NotSupportedException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(missingSecond)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(truncated)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(trailing)).Throws<InvalidDataException>();
    }

    /// <summary>Verifies file order and exact payload boundaries for two version-30 ASCII bodies.</summary>
    [Test]
    public async Task Should_read_multiple_version_30_ascii_bodies_in_file_order()
    {
        var (original, expected) = await ReadOldBox();
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(original)))
            .IsEqualTo("4FC3AD6130EC5B812CCEA24482AF73034958971BEAF16EB90960C7AAE41DAF4D");
        var headingLength = "//Brep Starts\n"u8.Length;
        var oldColorEnd = "//Brep Starts\n1e0 0e0 0e0 - Color\n"u8.Length;
        byte[] other = [.. original.AsSpan(0, headingLength), .. "0.125 0.5 0.875 - Color\n"u8,
            .. original.AsSpan(oldColorEnd)];
        var prefix = AsciiBodyPrefix(30000000, 2);
        byte[] separator = "\r\n\r\n[Brep #1]############\r\n"u8.ToArray();
        byte[] part = [.. prefix, .. original, .. separator, .. other, .. " \r\n"u8];

        var result = LegacyPartFileReader.ReadAscii(part);
        await Assert.That(result.Version).IsEqualTo(30UL);
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(new long[] { 7, -3 })).IsTrue();
        await Assert.That(result.Body).IsNull();
        await Assert.That(result.Bodies.Length).IsEqualTo(2);
        part[prefix.Length] ^= 1;
        part[prefix.Length + original.Length + separator.Length] ^= 1;
        await VerifyAttachedBody(result.Bodies[0], original, new(1, 0, 0), LegacyDatabaseEncoding.Ascii, expected);
        await VerifyAttachedBody(result.Bodies[1], other, new(.125, .5, .875), LegacyDatabaseEncoding.Ascii, expected);
    }

    /// <summary>Verifies contiguous binary body tables, order, and transactional refusal of a truncated second table.</summary>
    [Test]
    public async Task Should_read_multiple_version_30_binary_bodies_in_file_order()
    {
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryLittleEndian;
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "old-31-binary-file");
        var expected = observations["old-31-binary"];
        var archive = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive)))
            .IsEqualTo("0A88AB6F05B9A34AE1339F045EF9C927502D605A2C8CAEFD84B4132ED169053B");
        var header = LegacyBrepFileHeader.Read(archive, encoding);
        await Assert.That((header.Version, header.BodyOffset)).IsEqualTo((31UL, 9));
        // With no attributes the captured v31 standalone body uses the same binary tables as a v30 part body.
        var original = archive[header.BodyOffset..];
        var color = new Vector3d(.125, .5, .875);
        var other = (byte[])original.Clone();
        BinaryWords(true, BitConverter.DoubleToInt64Bits(color.X), BitConverter.DoubleToInt64Bits(color.Y),
            BitConverter.DoubleToInt64Bits(color.Z)).CopyTo(other, 0);
        var prefix = BinaryWords(true, 30_000_000, 0, 2, 2, long.MinValue, -3);
        byte[] part = [.. prefix, .. original, .. other];

        var result = LegacyPartFileReader.ReadBinary(part, encoding);
        await Assert.That(result.Version).IsEqualTo(30UL);
        await Assert.That(result.BooleanTreeNodes.SequenceEqual(new long[] { long.MinValue, -3 })).IsTrue();
        await Assert.That(result.Body).IsNull();
        await Assert.That(result.Bodies.Length).IsEqualTo(2);
        await VerifyAttachedBody(result.Bodies[0], original, new(1, 0, 0), encoding, expected);
        await VerifyAttachedBody(result.Bodies[1], other, color, encoding, expected);
        var truncated = part[..^1];
        byte[] trailing = [.. part, 0];
        await Assert.That(() => LegacyPartFileReader.ReadBinary(truncated, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(trailing, encoding)).Throws<InvalidDataException>();
    }

    private static async Task VerifyAttachedBody(LegacyPartBrep body, byte[] payload, Vector3d color,
        LegacyDatabaseEncoding encoding, double[] expected, double accuracy = 1e-8)
    {
        await Assert.That(body.Encoding).IsEqualTo(encoding);
        await Assert.That(body.Color).IsEqualTo(color);
        await Assert.That(body.Payload.SequenceEqual(payload)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(body.Geometry);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((rebuilt.Vertices.Length, rebuilt.Edges.Length, rebuilt.Faces.Length))
            .IsEqualTo(((int)expected[2], (int)expected[3], (int)expected[4]));
        await Assert.That(rebuilt.GetVolume(relativeTolerance: 1e-9)).IsEqualTo(expected[0]).Within(accuracy);
        await Assert.That(rebuilt.GetSurfaceArea(relativeTolerance: 1e-9)).IsEqualTo(expected[1]).Within(accuracy);
    }

    /// <summary>Reads the archived box geometry reframed with source-derived ASCII color references and footer values.</summary>
    [Test]
    [Arguments(31)]
    [Arguments(32)]
    [Arguments(42)]
    public async Task Should_retain_ascii_surface_colors_and_exact_body_and_footer_payloads(int version)
    {
        var (box, expected, healer) = await ReadAsciiAttributedBoxSource(version);
        var bodyPayload = MakeAttributedAsciiBody(box, version);
        var footer = AttributedBoxFooter;
        var prefix = AsciiBodyPrefix(version * 1_000_000, 1, healer * 1_000_000);
        byte[] part = [.. prefix, .. Encoding.ASCII.GetBytes(bodyPayload + footer), .. " \r\n"u8];

        var read = LegacyPartFileReader.ReadAscii(part);
        await Assert.That(read.Version).IsEqualTo((ulong)version);
        await Assert.That(read.HealerVersion).IsEqualTo((ulong)healer);
        await Assert.That(read.BooleanTreeNodes.SequenceEqual(new long[] { 7, -3 })).IsTrue();
        var attached = read.Bodies.Single();
        await Assert.That(ReferenceEquals(read.Body, attached)).IsTrue();
        await Assert.That(attached.HasEmbeddedColor).IsFalse();
        await Assert.That(attached.Color).IsEqualTo(default(Vector3d));
        await Assert.That(attached.BodyAttributes.IsEmpty).IsTrue();
        var colors = attached.SurfaceColors;
        await Assert.That(colors.Length).IsEqualTo(2);
        await Assert.That(colors[0]).IsEqualTo(new LegacyPartSurfaceColor(1, 1, new(.125, .5, .875)));
        await Assert.That(colors[1]).IsEqualTo(new LegacyPartSurfaceColor(4, 0, new(.75, .25, 0)));
        part[prefix.Length] ^= 1;
        part[prefix.Length + bodyPayload.Length] ^= 1;
        await Assert.That(read.AttributeTablePayload.SequenceEqual(Encoding.ASCII.GetBytes(footer))).IsTrue();
        await VerifyAttachedBody(attached, Encoding.ASCII.GetBytes(bodyPayload), default, LegacyDatabaseEncoding.Ascii, expected);
    }

    /// <summary>Refuses a non-surface reference, unsupported attribute kind, undefined slot, or truncated ASCII footer.</summary>
    [Test]
    [Arguments(31)]
    [Arguments(32)]
    [Arguments(42)]
    public async Task Should_refuse_unmodeled_or_malformed_ascii_attributes(int version)
    {
        var (box, _, healer) = await ReadAsciiAttributedBoxSource(version);
        var payload = MakeAttributedAsciiBody(box, version);
        var prefix = AsciiBodyPrefix(version * 1_000_000, 1, healer * 1_000_000);
        var footer = AttributedBoxFooter;

        var unsupportedOwner = version == 32
            ? payload.Replace("\n0 0 0 0 1 0 1\n0\n", "\n0 0 0 0 1 0 1\n1 0\n", StringComparison.Ordinal)
            : payload.Replace("//Brep Starts\n0\n", "//Brep Starts\n1 0\n", StringComparison.Ordinal);
        byte[] misplacedAttribute = [.. prefix, .. Encoding.ASCII.GetBytes(unsupportedOwner + footer)];
        byte[] unknownClass = [.. prefix, .. Encoding.ASCII.GetBytes(
            payload + footer.Replace("100 0 0 3 0", "101 0 0 3 0", StringComparison.Ordinal))];
        byte[] undeclared = [.. prefix, .. Encoding.ASCII.GetBytes(
            payload.Replace("1 1\n2 - Surface", "1 7\n2 - Surface", StringComparison.Ordinal) + footer)];
        byte[] truncated = [.. prefix, .. Encoding.ASCII.GetBytes(payload + footer[..^3])];
        await Assert.That(() => LegacyPartFileReader.ReadAscii(misplacedAttribute)).Throws<NotSupportedException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(unknownClass)).Throws<NotSupportedException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(undeclared)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(truncated)).Throws<InvalidDataException>();
    }

    /// <summary>Preserves repeated body references in file order and resolves shared body and surface colors.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_v32_body_attributes_and_share_color_with_surfaces(bool multipart)
    {
        var (oldBox, expected) = await ReadOldBox();
        var source = MakeAttributedAsciiBody(oldBox, 32);
        var payload = source.Replace("//Brep Starts\n0\n", "//Brep Starts\n5 4 2 3 1 4\n", StringComparison.Ordinal);
        var second = source.Replace("//Brep Starts\n0\n", "//Brep Starts\n2 1 4\n", StringComparison.Ordinal);
        var continuation = multipart ? "\n\n[Brep #1]\n" + second : "";
        var footer = AttributedBoxFooter.Replace("2 //", "5 //", StringComparison.Ordinal) +
            "\nAttribute #2\n9511 0 0 0 0\n\nAttribute #3\n9506 0 1 0 8\n-7 \n    Face\n" +
            "\nAttribute #4\n100 0 0 3 0\n.25 .75 .5\n";
        var prefix = AsciiBodyPrefix(32_000_000, multipart ? 2 : 1);
        byte[] MakePart(string content, string attributes) => [.. prefix, .. Encoding.ASCII.GetBytes(content + continuation + attributes)];

        var part = MakePart(payload, footer);
        var read = LegacyPartFileReader.ReadAscii(part);
        await Assert.That(read.Bodies.Length).IsEqualTo(multipart ? 2 : 1);
        var body = read.Bodies[0];
        if (multipart)
            await Assert.That(read.Body).IsNull();
        else
            await Assert.That(ReferenceEquals(read.Body, body)).IsTrue();
        await Assert.That(body.HasEmbeddedColor).IsFalse();
        await Assert.That(body.SurfaceColors.SequenceEqual(new LegacyPartSurfaceColor[]
        {
            new(1, 1, new(.125, .5, .875)), new(4, 0, new(.75, .25, 0)),
        })).IsTrue();
        var attributes = body.BodyAttributes;
        await Assert.That(attributes.Select(attribute => (attribute.AttributeIndex, attribute.Id, attribute.Behavior))
            .SequenceEqual(new[] { (4, 100UL, 0L), (2, 9511UL, 0L), (3, 9506UL, 0L), (1, 100UL, 0L), (4, 100UL, 0L) }))
            .IsTrue();
        await Assert.That(attributes[0].Reals.SequenceEqual(new[] { .25, .75, .5 })).IsTrue();
        await Assert.That(attributes[1].Integers.IsEmpty && attributes[1].Reals.IsEmpty && attributes[1].Characters.IsEmpty).IsTrue();
        await Assert.That(attributes[2].Integers.SequenceEqual(new[] { -7L })).IsTrue();
        await Assert.That(attributes[2].Characters.AsSpan().SequenceEqual("    Face"u8)).IsTrue();
        await Assert.That(attributes[3].Reals.SequenceEqual(new[] { .125, .5, .875 })).IsTrue();
        await Assert.That(attributes[4]).IsEqualTo(attributes[0]);

        if (multipart)
        {
            var other = read.Bodies[1];
            await Assert.That(other.BodyAttributes.SequenceEqual(new[] { attributes[3], attributes[0] })).IsTrue();
            await Assert.That(other.SurfaceColors.SequenceEqual(body.SurfaceColors)).IsTrue();
            await VerifyAttachedBody(other, Encoding.ASCII.GetBytes(second), default, LegacyDatabaseEncoding.Ascii, expected);
        }

        part[prefix.Length] ^= 1;
        part[prefix.Length + payload.Length + continuation.Length] ^= 1;
        await Assert.That(read.AttributeTablePayload.SequenceEqual(Encoding.ASCII.GetBytes(footer))).IsTrue();
        await VerifyAttachedBody(body, Encoding.ASCII.GetBytes(payload), default, LegacyDatabaseEncoding.Ascii, expected);

        var genericAsColor = MakePart(payload.Replace("1 1\n2 - Surface", "1 3\n2 - Surface", StringComparison.Ordinal), footer);
        var truncatedList = MakePart(payload.Replace("5 4 2 3 1 4", "1048576 4", StringComparison.Ordinal), footer);
        var invalidBytes = MakePart(payload, footer.Replace("    Face\n", "    Faces\n", StringComparison.Ordinal));
        var unsupported = MakePart(payload, footer.Replace("9511 0 0 0 0", "9512 0 0 0 0", StringComparison.Ordinal));
        await Assert.That(() => LegacyPartFileReader.ReadAscii(genericAsColor)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(truncatedList)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(invalidBytes)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(unsupported)).Throws<NotSupportedException>();
    }

    /// <summary>Preserves the native ASCII 9515 signed copy attribute on its body owner.</summary>
    [Test]
    public async Task Should_retain_a_v32_ascii_signed_body_copy_attribute()
    {
        var (box, expected) = await ReadOldBox();
        var source = MakeAttributedAsciiBody(box, 32);
        var payload = source.Replace("//Brep Starts\n0\n", "//Brep Starts\n1 2\n", StringComparison.Ordinal);
        // The 9515 declaration and signed value are from body 0, slot 3 of ss_plane_sph1.smp.
        var footer = AttributedBoxFooter.Replace("2 //", "3 //", StringComparison.Ordinal) +
            "\nAttribute #2\n9515 0 1 0 0\n7 \n";
        var prefix = AsciiBodyPrefix(32_000_000, 1);
        byte[] MakePart(string content, string attributes) => [.. prefix, .. Encoding.ASCII.GetBytes(content + attributes)];

        var bytes = MakePart(payload, footer);
        var result = LegacyPartFileReader.ReadAscii(bytes);
        var body = result.Bodies.Single();
        var value = body.BodyAttributes.Single();
        await Assert.That((value.AttributeIndex, value.Id, value.Behavior)).IsEqualTo((2, 9515UL, 0L));
        await Assert.That(value.Integers.SequenceEqual(new[] { 7L })).IsTrue();
        await Assert.That(value.Reals.IsEmpty && value.Characters.IsEmpty).IsTrue();
        Array.Clear(bytes);
        await Assert.That(result.AttributeTablePayload.SequenceEqual(Encoding.ASCII.GetBytes(footer))).IsTrue();
        await VerifyAttachedBody(body, Encoding.ASCII.GetBytes(payload), default, LegacyDatabaseEncoding.Ascii, expected);

        var nonCopy = MakePart(payload, footer.Replace("9515 0 1 0 0", "9515 1 1 0 0", StringComparison.Ordinal));
        var excessiveFields = MakePart(payload, footer.Replace("\n7 \n", "\n7 8\n", StringComparison.Ordinal));
        var genericAsColor = MakePart(payload.Replace("1 1\n2 - Surface", "1 2\n2 - Surface", StringComparison.Ordinal), footer);
        await Assert.That(() => LegacyPartFileReader.ReadAscii(nonCopy)).Throws<NotSupportedException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(excessiveFields)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(genericAsColor)).Throws<InvalidDataException>();
    }

    /// <summary>Keeps the native UV-curve and surface copy attributes on their original geometry rows.</summary>
    [Test]
    public async Task Should_retain_v32_ascii_uv_curve_and_surface_copy_attributes()
    {
        var (box, expected) = await ReadOldBox();
        const string uvBoundary = "0\n1 - UV-Curve:";
        const string surfaceBoundary = "0\n1 - Surface";
        var input = MakeAttributedAsciiBody(box, 32);
        var payload = input.Replace(uvBoundary, "1 2\n1 - UV-Curve:", StringComparison.Ordinal)
            .Replace(surfaceBoundary, "1 3\n1 - Surface", StringComparison.Ordinal);
        // These two declarations and data are from the UV and surface tables of ss_plane_sph1.smp.
        var footer = AttributedBoxFooter.Replace("2 //", "4 //", StringComparison.Ordinal) +
            "\nAttribute #2\n9506 0 1 0 8\n1 \nBnd2dCrv\n" +
            "\nAttribute #3\n9506 0 1 0 8\n0 \n FaceSrf\n";
        var prefix = AsciiBodyPrefix(32_000_000, 1);
        byte[] MakePart(string body, string table) => [.. prefix, .. Encoding.ASCII.GetBytes(body + table)];

        var bytes = MakePart(payload, footer);
        var result = LegacyPartFileReader.ReadAscii(bytes);
        var body = result.Bodies.Single();
        var attributes = body.GeometryAttributes;
        await Assert.That(attributes.Select(attribute => (attribute.Owner, attribute.RowIndex, attribute.Attribute.AttributeIndex))
            .SequenceEqual([(LegacyPartGeometryOwner.UvCurve, 0, 2), (LegacyPartGeometryOwner.Surface, 0, 3)])).IsTrue();
        await Assert.That(attributes[0].Attribute.Integers.SequenceEqual(new[] { 1L })).IsTrue();
        await Assert.That(attributes[0].Attribute.Characters.AsSpan().SequenceEqual("Bnd2dCrv"u8)).IsTrue();
        await Assert.That(attributes[1].Attribute.Integers.SequenceEqual(new[] { 0L })).IsTrue();
        await Assert.That(attributes[1].Attribute.Characters.AsSpan().SequenceEqual(" FaceSrf"u8)).IsTrue();
        await Assert.That(body.SurfaceColors.Length).IsEqualTo(2);
        await Assert.That(body.BodyAttributes.IsEmpty).IsTrue();
        Array.Clear(bytes);
        await Assert.That(result.AttributeTablePayload.SequenceEqual(Encoding.ASCII.GetBytes(footer))).IsTrue();
        await VerifyAttachedBody(body, Encoding.ASCII.GetBytes(payload), default, LegacyDatabaseEncoding.Ascii, expected);

        var wrongOwner = MakePart(payload, footer.Replace("Bnd2dCrv", " FaceSrf", StringComparison.Ordinal));
        var badIndex = MakePart(payload.Replace("1 2\n1 - UV-Curve:", "1 4\n1 - UV-Curve:", StringComparison.Ordinal), footer);
        await Assert.That(() => LegacyPartFileReader.ReadAscii(wrongOwner)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(badIndex)).Throws<InvalidDataException>();
    }

    /// <summary>Refuses a curve type outside the version-42 ASCII attached body's supported native table.</summary>
    [Test]
    public async Task Should_refuse_an_unsupported_spatial_curve_in_a_version_42_ascii_body()
    {
        var (box, _, healer) = await ReadAsciiAttributedBoxSource(42);
        var payload = MakeAttributedAsciiBody(box, 42)
            .Replace("Object Type 14010\nCurve Dim 3", "Object Type 14033\nCurve Dim 3", StringComparison.Ordinal);
        byte[] part = [.. AsciiBodyPrefix(42_000_000, 1, healer * 1_000_000), .. Encoding.ASCII.GetBytes(payload + AttributedBoxFooter)];
        await Assert.That(() => LegacyPartFileReader.ReadAscii(part)).Throws<NotSupportedException>();
    }

    private const string AttributedBoxFooter = "################\n2 // Total number of attributes\n" +
        "\nAttribute #0\n100 0 0 3 0\n0.75 0.25 0\n\nAttribute #1\n100 0 0 3 0\n0.125 0.5 0.875\n";

    /// <summary>Reads both byte orders of each archived binary box reframed with source-derived color references and footer.</summary>
    [Test]
    [Arguments(31UL, false)]
    [Arguments(31UL, true)]
    [Arguments(32UL, false)]
    [Arguments(32UL, true)]
    [Arguments(42UL, false)]
    [Arguments(42UL, true)]
    public async Task Should_retain_binary_surface_colors_on_the_archived_box(ulong version, bool littleEndian)
    {
        var (key, checksum, sourceEncoding, footerOffset) = version switch
        {
            31 => ("old-31-binary", "0A88AB6F05B9A34AE1339F045EF9C927502D605A2C8CAEFD84B4132ED169053B",
                LegacyDatabaseEncoding.BinaryLittleEndian, 8796),
            32 => ("old-32-big", "FA48B4D361AE656912B03470D8164A3CF31945348464339C3FBF992B65FED21A",
                LegacyDatabaseEncoding.BinaryBigEndian, 11100),
            42 when littleEndian => ("box-binary", "558C8CD8863AC41D464509D8B62ACD8940CD4FF5F3A0CC75EBFB0B7D70E0BB4E",
                LegacyDatabaseEncoding.BinaryLittleEndian, 14604),
            42 => ("box-big", "BA07F6A86F3584ADA47C69BA21580DDCF7A0C8114EDB735A17A2217F94E26AF3",
                LegacyDatabaseEncoding.BinaryBigEndian, 14604),
            _ => throw new ArgumentOutOfRangeException(nameof(version)),
        };
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", key + "-file");
        var archive = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive))).IsEqualTo(checksum);
        var header = LegacyBrepFileHeader.Read(archive, sourceEncoding);
        await Assert.That((header.Version, header.HealerVersion, header.BodyOffset))
            .IsEqualTo((version, version == 42 ? 10UL : 0UL, version == 42 ? 18 : 9));
        var expected = LegacyBrepFileReader.Read(archive, sourceEncoding);
        var (payload, firstReference) = MakeAttributedBinaryBox(archive, header.BodyOffset, version,
            sourceEncoding == LegacyDatabaseEncoding.BinaryLittleEndian, littleEndian);
        var prefix = BinaryWords(littleEndian, (long)version * 1_000_000, (long)header.HealerVersion * 1_000_000,
            2, 1, -7, long.MinValue);
        var footer = MakeBinaryColorFooter(littleEndian);
        byte[] part = [.. prefix, .. payload, .. footer];
        var encoding = littleEndian ? LegacyDatabaseEncoding.BinaryLittleEndian : LegacyDatabaseEncoding.BinaryBigEndian;

        var read = LegacyPartFileReader.ReadBinary(part, encoding);
        await Assert.That(read.Version).IsEqualTo(version);
        await Assert.That(read.HealerVersion).IsEqualTo(header.HealerVersion);
        await Assert.That(read.BooleanTreeNodes.SequenceEqual(new[] { -7L, long.MinValue })).IsTrue();
        var attached = read.Bodies.Single();
        await Assert.That(ReferenceEquals(read.Body, attached)).IsTrue();
        await Assert.That(attached.HasEmbeddedColor).IsFalse();
        await Assert.That(attached.SurfaceColors.SequenceEqual(new LegacyPartSurfaceColor[]
        {
            new(1, 1, new(.125, .5, .875)), new(4, 0, new(.75, .25, 0)),
        })).IsTrue();
        await Assert.That((prefix.Length + payload.Length, read.AttributeTablePayload.Length)).IsEqualTo((footerOffset, 136));
        await Assert.That(read.AttributeTablePayload.SequenceEqual(footer)).IsTrue();
        await VerifyAttachedBody(attached, payload, default, encoding, observations[version == 42 ? "box-binary" : key]);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(attached.Geometry)))
            .IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(expected)));

        var truncated = part[..^1];
        byte[] trailing = [.. part, 0];
        var outside = (byte[])part.Clone();
        BinaryWords(littleEndian, 2).CopyTo(outside, prefix.Length + firstReference);
        var unsupported = (byte[])part.Clone();
        BinaryWords(littleEndian, 101).CopyTo(unsupported, prefix.Length + payload.Length + sizeof(long));
        var bodyAttribute = (byte[])part.Clone();
        BinaryWords(littleEndian, 1).CopyTo(bodyAttribute, prefix.Length);
        await Assert.That(() => LegacyPartFileReader.ReadBinary(truncated, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(trailing, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(outside, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(unsupported, encoding)).Throws<NotSupportedException>();
        if (version == 32)
            await Assert.That(() => LegacyPartFileReader.ReadBinary(bodyAttribute, encoding)).Throws<InvalidDataException>();
        else
            await Assert.That(() => LegacyPartFileReader.ReadBinary(bodyAttribute, encoding)).Throws<NotSupportedException>();
    }

    /// <summary>Resolves direct v32 attributes on two attached bodies and retains raw character bytes in both byte orders.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_v32_binary_body_attributes_in_file_order(bool littleEndian)
    {
        const string key = "old-32-big";
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", key + "-file");
        var archive = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive)))
            .IsEqualTo("FA48B4D361AE656912B03470D8164A3CF31945348464339C3FBF992B65FED21A");
        var header = LegacyBrepFileHeader.Read(archive, LegacyDatabaseEncoding.BinaryBigEndian);
        var (tables, firstReference) = MakeAttributedBinaryBox(archive, header.BodyOffset, 32,
            capturedLittleEndian: false, littleEndian: littleEndian);
        var firstRoot = BinaryWords(littleEndian, 4, 3, 2, 1, 3);
        var secondRoot = BinaryWords(littleEndian, 2, 1, 3);
        byte[] first = [.. firstRoot, .. tables[sizeof(long)..]];
        byte[] second = [.. secondRoot, .. tables[sizeof(long)..]];

        var prefix = BinaryWords(littleEndian, 32_000_000, 0, 2, 2, -7, long.MinValue);
        var colors = MakeBinaryColorFooter(littleEndian);
        // Use the generic declarations observed in the v32 ASCII part with a binary signed value and positional bytes.
        const long signed = long.MinValue + 7;
        byte[] characters = [0x20, 0x00, 0x0A, 0x0D, 0xFF, (byte)'C', (byte)'A', (byte)'D'];
        byte[] footer = [.. BinaryWords(littleEndian, 4), .. colors[sizeof(long)..],
            .. BinaryWords(littleEndian, 9511, 0, 0, 0, 0, 9506, 0, 1, 0, characters.Length, signed), .. characters];
        byte[] part = [.. prefix, .. first, .. second, .. footer];
        var encoding = littleEndian ? LegacyDatabaseEncoding.BinaryLittleEndian : LegacyDatabaseEncoding.BinaryBigEndian;

        var result = LegacyPartFileReader.ReadBinary(part, encoding);
        await Assert.That(result.Body).IsNull();
        await Assert.That(result.Bodies.Length).IsEqualTo(2);
        var firstBody = result.Bodies[0];
        var secondBody = result.Bodies[1];
        var attributes = firstBody.BodyAttributes;
        await Assert.That(attributes.Select(attribute => (attribute.AttributeIndex, attribute.Id, attribute.Behavior))
            .SequenceEqual(new[] { (3, 9506UL, 0L), (2, 9511UL, 0L), (1, 100UL, 0L), (3, 9506UL, 0L) }))
            .IsTrue();
        await Assert.That(attributes[0].Integers.SequenceEqual(new[] { signed })).IsTrue();
        await Assert.That(attributes[0].Characters.AsSpan().SequenceEqual(characters)).IsTrue();
        await Assert.That(attributes[1].Integers.IsEmpty && attributes[1].Reals.IsEmpty && attributes[1].Characters.IsEmpty).IsTrue();
        await Assert.That(attributes[2].Reals.SequenceEqual(new[] { .125, .5, .875 })).IsTrue();
        await Assert.That(attributes[3]).IsEqualTo(attributes[0]);
        await Assert.That(secondBody.BodyAttributes.SequenceEqual(new[] { attributes[2], attributes[0] })).IsTrue();
        await Assert.That(firstBody.SurfaceColors.SequenceEqual(new LegacyPartSurfaceColor[]
        {
            new(1, 1, new(.125, .5, .875)), new(4, 0, new(.75, .25, 0)),
        })).IsTrue();
        await Assert.That(secondBody.SurfaceColors.SequenceEqual(firstBody.SurfaceColors)).IsTrue();
        await Assert.That(result.AttributeTablePayload.SequenceEqual(footer)).IsTrue();
        await VerifyAttachedBody(firstBody, first, default, encoding, observations[key]);
        await VerifyAttachedBody(secondBody, second, default, encoding, observations[key]);

        var genericAsColor = (byte[])part.Clone();
        BinaryWords(littleEndian, 3).CopyTo(genericAsColor, prefix.Length + firstRoot.Length + firstReference - sizeof(long));
        var invalidCount = (byte[])part.Clone();
        BinaryWords(littleEndian, 1_048_577).CopyTo(invalidCount, prefix.Length);
        var truncated = part[..^1];
        await Assert.That(() => LegacyPartFileReader.ReadBinary(genericAsColor, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(invalidCount, encoding)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadBinary(truncated, encoding)).Throws<InvalidDataException>();

        part[prefix.Length] ^= 1;
        part[^1] ^= 1;
        await Assert.That(firstBody.Payload.SequenceEqual(first)).IsTrue();
        await Assert.That(result.AttributeTablePayload.SequenceEqual(footer)).IsTrue();
        await Assert.That(attributes[0].Characters.AsSpan().SequenceEqual(characters)).IsTrue();
    }

    /// <summary>Retains the held cylinder, circular rims, seam, and colors from each captured version-42 encoding.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian)]
    public async Task Should_read_a_version_42_attached_cylinder(LegacyDatabaseEncoding encoding)
    {
        var ascii = encoding == LegacyDatabaseEncoding.Ascii;
        var key = ascii ? "cylinder-ascii" : "cylinder-binary";
        var checksum = ascii ? "437855759A5BA944F1C771001F709A98953A43D021C168965E0CFA797C10AFD6"
            : "6F557CD7913304FA7A84682B2BB9A150E13513F8EE949FB4A08E07CB021B4C63";
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", key + "-file");
        var archive = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive))).IsEqualTo(checksum);
        var header = LegacyBrepFileHeader.Read(archive, encoding);
        await Assert.That((header.Version, header.HealerVersion)).IsEqualTo((42UL, 10UL));

        var (prefix, payload, footer) = ascii
            ? (AsciiBodyPrefix(42_000_000, 1, 10_000_000),
                Encoding.ASCII.GetBytes(MakeAttributedAsciiBody(archive[header.BodyOffset..], 42, firstColorSurface: 0)),
                Encoding.ASCII.GetBytes(AttributedBoxFooter))
            : (BinaryWords(true, 42_000_000, 10_000_000, 2, 1, -7, long.MinValue),
                MakeAttributedBinaryCylinder(archive, header.BodyOffset), MakeBinaryColorFooter(littleEndian: true));
        if (!ascii)
            await Assert.That((prefix.Length + payload.Length, footer.Length)).IsEqualTo((7628, 136));

        byte[] part = [.. prefix, .. payload, .. footer];
        var read = ascii ? LegacyPartFileReader.ReadAscii(part) : LegacyPartFileReader.ReadBinary(part, encoding);
        await Assert.That((read.Version, read.HealerVersion)).IsEqualTo((42UL, 10UL));
        var body = read.Bodies.Single();
        await Assert.That(ReferenceEquals(read.Body, body)).IsTrue();
        await Assert.That(body.Geometry.IsManifoldSolid).IsTrue();
        await Assert.That(body.HasEmbeddedColor).IsFalse();
        await Assert.That(body.BodyAttributes.IsEmpty).IsTrue();
        await Assert.That(body.SurfaceColors.SequenceEqual(new LegacyPartSurfaceColor[]
        {
            new(0, 0, new(.75, .25, 0)), new(1, 1, new(.125, .5, .875)),
        })).IsTrue();
        await Assert.That(read.AttributeTablePayload.SequenceEqual(footer)).IsTrue();
        await VerifyAttachedBody(body, payload, default, encoding, observations[key], accuracy: 1e-7);

        var record = BrepConverter.ToRecordWithRadialUses(body.Geometry);
        var expected = BrepConverter.ToRecordWithRadialUses(LegacyBrepFileReader.Read(archive, encoding));
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(expected));
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord { Radius: 3 })).IsEqualTo(1);
        await Assert.That(record.Edges.Count(edge => edge.CurveLabel is CircleRecord { Radius: 3 })).IsEqualTo(2);
        await Assert.That(record.Edges.All(edge => edge.Uses is { Length: 2 })).IsTrue();
    }

    /// <summary>Retains the legacy composite wire's segment clocks, directions, and gaps beside an isolated point shell.</summary>
    [Test]
    public async Task Should_read_an_attached_v32_composite_wire_and_its_point_shell()
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "old-composite-file");
        var archive = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive)))
            .IsEqualTo("2B72D64072066AD4D92F40F55F5C621B5152A40A270F1E5997E2FC41237E7C09");
        var header = LegacyBrepFileHeader.Read(archive, LegacyDatabaseEncoding.Ascii);
        await Assert.That(header.Version).IsEqualTo(32UL);
        var bodyPayload = MakeAttributedAsciiBody(archive[header.BodyOffset..], 32, sourceHasPersistentTopology: true)
            .Replace("\n0 0.5 0.75\n", "\n0\n0 0.5 0.75\n", StringComparison.Ordinal)
            .Replace("\n0\n\n//Surface Data\n", "\n0\n0\n\n//Surface Data\n", StringComparison.Ordinal);
        const string footer = "################\n0 // Total number of attributes\n";
        var prefix = AsciiBodyPrefix(32_000_000, 1);
        byte[] MakePart(string content) => [.. prefix, .. Encoding.ASCII.GetBytes(content + footer)];

        var part = LegacyPartFileReader.ReadAscii(MakePart(bodyPayload));
        await Assert.That(part.Version).IsEqualTo(32UL);
        var body = part.Bodies.Single();
        await Assert.That(ReferenceEquals(part.Body, body)).IsTrue();
        await Assert.That(body.Payload.SequenceEqual(Encoding.ASCII.GetBytes(bodyPayload))).IsTrue();
        await Assert.That(part.AttributeTablePayload.SequenceEqual(Encoding.ASCII.GetBytes(footer))).IsTrue();
        await Assert.That(body.SurfaceColors.IsEmpty && body.BodyAttributes.IsEmpty).IsTrue();

        var geometry = body.Geometry;
        await Assert.That(geometry.CheckTopology()).IsEmpty();
        await Assert.That((geometry.Faces.Length, geometry.Edges.Length, geometry.Vertices.Length,
            geometry.Shells.Length, geometry.Regions.Length)).IsEqualTo((0, 1, 3, 2, 1));
        var shells = geometry.Shells.ToArray();
        await Assert.That(shells.Single(shell => !shell.WireEdges.IsEmpty).WireEdges.ToArray().SequenceEqual(new BrepEdgeId[] { new(0) }))
            .IsTrue();
        var point = shells.Single(shell => shell.Vertex.HasValue).Vertex!.Value;
        await Assert.That(geometry.GetVertex(point).Point).IsEqualTo(new Point3d(9, -3, 8));
        var edge = geometry.GetEdge(new(0));
        var native = observations["old-composite"];
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(native[0], native[1]));
        await Assert.That(edge.Curve).IsTypeOf<CompositeCurve3d>();
        var composite = (CompositeCurve3d)edge.Curve;
        await Assert.That(composite.Segments.Length).IsEqualTo(2);
        for (var i = 0; i < composite.Segments.Length; i++)
        {
            var offset = 2 + 8 * i;
            var domain = composite.GetSegmentDomain(i);
            await Assert.That(composite.Segments[i].Reversed).IsEqualTo(native[offset] == 0);
            await Assert.That(composite.Segments[i].GapToNext).IsEqualTo(native[offset + 1]);
            await Assert.That(composite.Evaluate(domain.Min, SplineKnotSide.Right))
                .IsEqualTo(new Point3d(native[offset + 2], native[offset + 3], native[offset + 4]));
            await Assert.That(composite.Evaluate(domain.Max, SplineKnotSide.Left))
                .IsEqualTo(new Point3d(native[offset + 5], native[offset + 6], native[offset + 7]));
        }

        var standalone = LegacyBrepFileReader.Read(archive, LegacyDatabaseEncoding.Ascii);
        await Assert.That(geometry.CheckBrep(BrepValidationLevel.Full).Findings.ToArray())
            .IsEqualTo(standalone.CheckBrep(BrepValidationLevel.Full).Findings.ToArray());

        var authoredChildAttribute = bodyPayload.Replace("\n0\n0 0.5 0.75\n", "\n1 0\n0 0.5 0.75\n", StringComparison.Ordinal);
        var missingChildList = bodyPayload.Replace("\n0\n0 0.5 0.75\n", "\n0 0.5 0.75\n", StringComparison.Ordinal);
        await Assert.That(() => LegacyPartFileReader.ReadAscii(MakePart(authoredChildAttribute))).Throws<NotSupportedException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(MakePart(missingChildList))).Throws<InvalidDataException>();
    }

    /// <summary>Retains an archived legacy offset sheet and its reconstructed trim in the attached body.</summary>
    [Test]
    [Arguments(30UL, LegacyDatabaseEncoding.Ascii)]
    [Arguments(32UL, LegacyDatabaseEncoding.Ascii)]
    [Arguments(32UL, LegacyDatabaseEncoding.BinaryLittleEndian)]
    public async Task Should_read_an_attached_legacy_offset_sheet(ulong version, LegacyDatabaseEncoding encoding)
    {
        var ascii = encoding == LegacyDatabaseEncoding.Ascii;
        var key = ascii ? "old-offset-30-ascii" : "old-offset-32-binary";
        var checksum = ascii ? "4051B88D279B62645064EB974686A8DDC9DFA6F01E4979B7F88A512E8D9A5252"
            : "3596B0F6B81BD299A040DA58F3EFD01AFB14E272E0A310A99B5B00A7F752E38C";
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", key + "-file");
        var archive = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive))).IsEqualTo(checksum);
        var header = LegacyBrepFileHeader.Read(archive, encoding);
        await Assert.That(header.Version).IsEqualTo(ascii ? 30UL : 32UL);

        var prefix = ascii ? AsciiBodyPrefix((int)version * 1_000_000, 1)
            : BinaryWords(true, 32_000_000, 0, 2, 1, -7, long.MinValue);
        var (payload, footer) = version == 30 ? (archive, Array.Empty<byte>()) : ascii
            ? (Encoding.ASCII.GetBytes(MakeAttributedAsciiBody(archive, 32, firstColorSurface: 0)),
                Encoding.ASCII.GetBytes("################\n1 // Total number of attributes\n\n" +
                    "Attribute #0\n100 0 0 3 0\n.75 .25 0\n"))
            : (MakeAttributedBinaryPart(archive, header.BodyOffset, [
                    ([109, 169, 221, 257, 357], 1, null),
                    ([413], 3, null),
                    ([529], 2, null),
                    ([617, 681, 1103], 1, null),
                    ([1309], 1, 0),
                ]),
                BinaryWords(true, 1, 100, 0, 0, 3, 0, BitConverter.DoubleToInt64Bits(.75), BitConverter.DoubleToInt64Bits(.25), 0));
        if (!ascii)
            await Assert.That((prefix.Length + payload.Length, footer.Length)).IsEqualTo((1452, 72));

        byte[] input = [.. prefix, .. payload, .. footer];
        var read = ascii ? LegacyPartFileReader.ReadAscii(input) : LegacyPartFileReader.ReadBinary(input, encoding);
        await Assert.That(read.Version).IsEqualTo(version);
        var body = read.Bodies.Single();
        await Assert.That(ReferenceEquals(read.Body, body)).IsTrue();
        await Assert.That(body.HasEmbeddedColor).IsEqualTo(version == 30);
        await Assert.That(body.Color).IsEqualTo(version == 30 ? new Vector3d(1, 0, 0) : default);
        await Assert.That(body.BodyAttributes.IsEmpty).IsTrue();
        if (version == 30)
            await Assert.That(body.SurfaceColors.IsEmpty).IsTrue();
        else
            await Assert.That(body.SurfaceColors.Single()).IsEqualTo(new LegacyPartSurfaceColor(0, 0, new(.75, .25, 0)));
        await Assert.That(body.Payload.SequenceEqual(payload)).IsTrue();
        await Assert.That(read.AttributeTablePayload.SequenceEqual(footer)).IsTrue();

        var geometry = body.Geometry;
        await Assert.That((geometry.Faces.Length, geometry.Edges.Length, geometry.Vertices.Length)).IsEqualTo((1, 1, 1));
        await Assert.That(geometry.IsManifoldSolid).IsFalse();
        await Assert.That(geometry.GetEdge(new(0)).Interval).IsEqualTo(new ParameterInterval(0, 1));
        var face = geometry.GetFace(new(0));
        var sample = observations[key];
        var point = face.Surface.Evaluate(sample[0], sample[1]);
        await Assert.That(point.OffsetFrom(new(sample[2], sample[3], sample[4])).Length).IsLessThanOrEqualTo(1e-10);

        var record = BrepConverter.ToRecordWithRadialUses(geometry);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var strict = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(strict.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(strict.GetSurfaceArea(relativeTolerance: 1e-9)).IsEqualTo(4 * Math.PI).Within(1e-9);
        var expected = BrepConverter.ToRecordWithRadialUses(LegacyBrepFileReader.Read(archive, encoding));
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(expected));
    }

    private static byte[] MakeAttributedBinaryCylinder(byte[] archive, int bodyOffset) =>
        MakeAttributedBinaryPart(archive, bodyOffset, [
            ([118, 162, 222, 274, 326, 362, 398, 434, 470, 506, 606, 698, 790], 1, null),
            ([846, 894, 942], 3, null),
            ([1058, 1158, 1258, 1358, 1458, 1558], 2, null),
            ([1646, 1726, 1806, 1870, 1926, 2044, 2154, 2264, 2374, 2732, 3090, 3316, 3982, 4648], 1, null),
            ([6538], 1, 0),
            ([6864], 1, 1),
            ([7190], 1, null),
        ]);

    private static byte[] MakeAttributedBinaryPart(byte[] archive, int bodyOffset,
        (int[] RowEnds, int Lists, int? ColorIndex)[] sections)
    {
        // Offsets immediately after outer database rows in the exact little-endian standalone capture.
        // A nested curve or surface record stays in its original byte span.
        using var payload = new MemoryStream();
        var at = bodyOffset + 3 * sizeof(long);
        payload.Write(BinaryWords(true, 0)); // The root index count replaces the standalone RGB triple.
        foreach (var (rowEnds, lists, colorIndex) in sections)
        {
            var attributes = colorIndex is { } index ? BinaryWords(true, 1, index) : BinaryWords(true, new long[lists]);
            foreach (var end in rowEnds)
            {
                payload.Write(archive.AsSpan(at, end - at));
                payload.Write(attributes);
                at = end;
            }
        }
        if (at != archive.Length)
            throw new InvalidDataException("The archived body disagrees with its binary row layout.");
        return payload.ToArray();
    }

    private static byte[] MakeBinaryColorFooter(bool littleEndian) => BinaryWords(littleEndian, 2,
        100, 0, 0, 3, 0, BitConverter.DoubleToInt64Bits(.75), BitConverter.DoubleToInt64Bits(.25), 0,
        100, 0, 0, 3, 0, BitConverter.DoubleToInt64Bits(.125), BitConverter.DoubleToInt64Bits(.5), BitConverter.DoubleToInt64Bits(.875));

    private static (byte[] Payload, int FirstReference) MakeAttributedBinaryBox(byte[] archive, int bodyOffset,
        ulong version, bool capturedLittleEndian, bool littleEndian)
    {
        // The attached root attribute count takes the place of the standalone three-word RGB value.
        using var payload = new MemoryStream();
        var topologyWords = version == 31 ? 0 : 3;
        var lineUvCount = 0;
        var at = bodyOffset + 3 * sizeof(long);
        payload.Write(BinaryWords(littleEndian, 0));
        CopyWords(1);
        CopyFlag();
        CopyFlag();
        Require(CopyWord() == 2 && CopyWord() == 0);
        for (var i = 0; i < 2; i++) { CopyWords(topologyWords + 2); CopyFlag(); EmptyLists(1); }
        CopyRows(2, 1, () => { CopyWords(topologyWords); Require(CopyWord() == 0); CopyWords(2); CopyFlag(); }); // Face shells.
        Require(CopyWord() == 0); // Composite face count.
        CopyRows(12, 1, () => { CopyWords(topologyWords + 1); CopyFlag(); }); // Face uses.
        CopyRows(6, 1, () => { CopyWords(topologyWords + 8); CopyFlag(maximum: 2); }); // Faces.
        CopyRows(6, 3, () => { CopyWords(topologyWords); Require(CopyWord() == 0); CopyWords(2); }); // Loop and two loop uses.
        Require(CopyWord() == 0); // Composite edge count.
        CopyRows(24, 2, () => // Mated edge uses.
        {
            CopyWords(2 * topologyWords);
            Require(CopyWord() == 0);
            CopyWords(2);
            CopyFlag();
            CopyWords(3);
        });
        CopyRows(12, 1, () => CopyWords(topologyWords + 7)); // Edges.
        CopyRows(8, 1, () => CopyWords(topologyWords + 4)); // Vertices.
        CopyRows(24, 1, () => CopyCurve(2));
        Require(lineUvCount == (version == 42 ? 12 : 0));
        CopyRows(12, 1, () => CopyCurve(3));
        Require(CopyWord() == 6);
        var firstReference = -1;
        for (var surface = 0; surface < 6; surface++)
        {
            if (version == 42)
            {
                Require(CopyWord() == 15011);
                CopyWords(15); // Plane frame, analytic domain, and UV scale.
            }
            else
                Require(CopyWord() == 15002);
            Require(CopyWord() == 1 && CopyWord() == 1);
            Require(CopyShort() == 1 && CopyShort() == 1 && CopyShort() == 0);
            if (version == 42)
                Require(CopyWord() == 1 && CopyWord() == 9); // Knot type and planar form.
            CopyWords(4 * 3 + 4 + 4);
            var attribute = surface switch { 1 => 1, 4 => 0, _ => -1 };
            if (surface == 1)
                firstReference = (int)payload.Position + sizeof(long);
            payload.Write(attribute < 0 ? BinaryWords(littleEndian, 0) : BinaryWords(littleEndian, 1, attribute));
        }
        Require(at == archive.Length && firstReference >= 0);
        return (payload.ToArray(), firstReference);

        void CopyRows(int count, int lists, Action copyRow)
        {
            Require(CopyWord() == count);
            for (var i = 0; i < count; i++)
            {
                copyRow();
                EmptyLists(lists);
            }
        }

        void CopyCurve(short dimension)
        {
            var type = CopyWord();
            if (version == 42)
            {
                Require(CopyWord() == dimension);
                if (type == 14010)
                {
                    CopyWords(9); // Line origin, direction, analytic domain, and scale.
                    CopyFlag();
                    if (dimension == 2)
                        lineUvCount++;
                }
                else
                    Require(type == 14033 && dimension == 2);
            }
            else
                Require(type == 14033);

            Require(CopyWord() == 1 && CopyShort() == 1 && CopyShort() == 0 && CopyShort() == dimension);
            if (version == 42)
                Require(CopyWord() is >= 1 and <= 4 && CopyWord() is >= 0 and <= 6); // Knot type and spline form.
            CopyWords(2 * dimension + 4);
        }

        void EmptyLists(int count)
        {
            for (var i = 0; i < count; i++)
                payload.Write(BinaryWords(littleEndian, 0));
        }

        void CopyWords(int count)
        {
            for (var i = 0; i < count; i++)
                _ = CopyWord();
        }

        long CopyWord()
        {
            var encoded = archive.AsSpan(at, sizeof(long));
            var value = capturedLittleEndian ? BinaryPrimitives.ReadInt64LittleEndian(encoded) : BinaryPrimitives.ReadInt64BigEndian(encoded);
            at += sizeof(long);
            payload.Write(BinaryWords(littleEndian, value));
            return value;
        }

        short CopyShort()
        {
            var source = archive.AsSpan(at, sizeof(short));
            var value = capturedLittleEndian ? BinaryPrimitives.ReadInt16LittleEndian(source) : BinaryPrimitives.ReadInt16BigEndian(source);
            at += sizeof(short);
            Span<byte> encoded = stackalloc byte[sizeof(short)];
            if (littleEndian)
                BinaryPrimitives.WriteInt16LittleEndian(encoded, value);
            else
                BinaryPrimitives.WriteInt16BigEndian(encoded, value);
            payload.Write(encoded);
            return value;
        }

        void CopyFlag(int maximum = 1)
        {
            // Native scalar WriteBoolean emits four unswapped bytes in both byte orders.
            var field = archive.AsSpan(at, sizeof(int));
            Require((uint)BinaryPrimitives.ReadInt32LittleEndian(field) <= (uint)maximum);
            at += sizeof(int);
            payload.Write(field);
        }

        static void Require(bool condition)
        {
            if (!condition)
                throw new InvalidDataException("The archived box disagrees with its binary row layout.");
        }
    }

    private static string MakeAttributedAsciiBody(byte[] sourceBody, int version, int firstColorSurface = 4,
        bool sourceHasPersistentTopology = false)
    {
        const string surfaceTable = "//Surface Data";
        var rows = Encoding.ASCII.GetString(sourceBody).Split('\n');
        var output = new List<string> { "//Brep Starts", "0" };
        var section = "";
        var geometryIndex = -1;
        for (var i = 2; i < rows.Length; i++)
        {
            var line = rows[i];
            if (line.EndsWith(" Data", StringComparison.Ordinal) && line.StartsWith("//", StringComparison.Ordinal))
                section = line;
            var fields = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
            var numberedRow = fields.Length > 1 && int.TryParse(fields[0], out _);
            if (section is "// UV-Curve Data" or "// 3D-Curve Data" or surfaceTable)
            {
                if (line.Length == 0 || numberedRow && fields[1] == "-")
                {
                    if (geometryIndex >= 0)
                    {
                        var indices = geometryIndex == 1 ? "1 1" : geometryIndex == firstColorSurface ? "1 0" : "0";
                        output.Add(section == surfaceTable ? indices : "0");
                    }
                    geometryIndex = line.Length == 0 ? -1 : int.Parse(fields[0], System.Globalization.CultureInfo.InvariantCulture);
                }
                output.Add(line);
                continue;
            }

            if (!numberedRow || !char.IsAsciiDigit(fields[1][0]))
            {
                output.Add(line);
                continue;
            }

            // Version 32 adds three persistent fields, and a second triplet on a mated edge-use row.
            if (version == 32 && !sourceHasPersistentTopology)
            {
                var start = line.IndexOf(' ');
                var metadata = section == "//Edgeuse Data" ? " 0 0 0 0 0 0" : " 0 0 0";
                line = line[..start] + metadata + line[start..];
            }
            output.Add(line);
            if (section == "//Face Data")
                output.Add(rows[++i]);
            var lists = section switch { "//Loop Data" => 3, "//Edgeuse Data" => 2, _ => 1 };
            for (var list = 0; list < lists; list++)
                output.Add("0");
        }
        return string.Join("\n", output);
    }

    private static byte[] AsciiBodyPrefix(int versionedCurveCount, int bodyCount, int versionedSurfaceCount = 0) =>
        Encoding.ASCII.GetBytes(FormattableString.Invariant(
            $"{Header}//   (1) {versionedCurveCount} Curves\n//   (2) {versionedSurfaceCount} Surfaces\n//   (3) 2 Boolean Tree Nodes\n//   (4) {bodyCount} Breps\n\n// Boolean Trees\n7\n-3\n\n\n\n\n[Brep #0]\n"));

    private static async Task<(byte[] Payload, double[] Observations, int Healer)> ReadAsciiAttributedBoxSource(int version)
    {
        if (version != 42)
        {
            var (payload, expected) = await ReadOldBox();
            return (payload, expected, 0);
        }

        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "box-ascii-file");
        var capture = System.Convert.FromHexString(raw.GetString()!);
        await Assert.That(System.Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(capture)))
            .IsEqualTo("25DC605EF9E4C73654842932AED667D0D667AE76CB74B0C5941D354107076513");
        var header = LegacyBrepFileHeader.Read(capture, LegacyDatabaseEncoding.Ascii);
        await Assert.That((header.Version, header.HealerVersion)).IsEqualTo((42UL, 10UL));
        return (capture[header.BodyOffset..], observations["box-ascii"], (int)header.HealerVersion);
    }

    private static async Task<(byte[] Payload, double[] Observations)> ReadOldBox()
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord(
            "legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "old-30-ascii-file");
        return (System.Convert.FromHexString(raw.GetString()!), observations["old-30-ascii"]);
    }

    private static byte[] BinaryWords(bool littleEndian, params long[] words)
    {
        var bytes = new byte[words.Length * sizeof(long)];
        for (var index = 0; index < words.Length; index++)
        {
            var field = bytes.AsSpan(index * sizeof(long), sizeof(long));
            if (littleEndian)
                BinaryPrimitives.WriteInt64LittleEndian(field, words[index]);
            else
                BinaryPrimitives.WriteInt64BigEndian(field, words[index]);
        }
        return bytes;
    }

    /// <summary>Verifies that a B-rep or attribute-bearing part cannot lose its unsupported data.</summary>
    [Test]
    public async Task Should_refuse_to_drop_an_authored_part_section()
    {
        var body = Encoding.ASCII.GetBytes(NativeEmptyPart.Replace("0 Breps", "1 Breps", StringComparison.Ordinal));
        var attributes = Encoding.ASCII.GetBytes(NativeEmptyPart.Replace("0 // Total", "1 // Total", StringComparison.Ordinal));
        await Assert.That(() => LegacyPartFileReader.ReadAscii(body)).Throws<InvalidDataException>();
        await Assert.That(() => LegacyPartFileReader.ReadAscii(attributes)).Throws<NotSupportedException>();
    }
}
