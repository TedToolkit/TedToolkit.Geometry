using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.RegularExpressions;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBrepSpatialConicWriterTests
{
    /// <summary>Keeps the pinned body's typed circular edge carriers and their exact spatial and UV clocks.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_keep_a_circular_carrier_on_the_original_standalone_body(LegacyDatabaseEncoding encoding)
    {
        const LegacyDatabaseEncoding little = LegacyDatabaseEncoding.BinaryLittleEndian;
        const string hash = "CB5C50357FA967475D1667F0577A5F755A0FE33EA1620DB8315E5A60859CE91B";
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "curved_strip_join_body.smb");
        var bytes = await File.ReadAllBytesAsync(path);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(hash);
        var body = LegacyBrepFileReader.Read(bytes, little);
        var written = LegacyBrepFileWriter.Write(body, encoding);
        var restored = LegacyBrepFileReader.Read(written, encoding);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(body.GetMaterialCensus());
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length))
            .IsEqualTo((body.Faces.Length, body.Edges.Length, body.Vertices.Length));

        // The pinned v42 binary edge table references spatial curves 1 and 13 at these byte offsets.
        foreach (var (index, offset, size) in new[] { (1, 17704, 566), (13, 20492, 366) })
        {
            var original = ReadCircle(bytes.AsSpan(offset, size), little);
            var id = new BrepEdgeId(index);
            var before = body.GetEdge(id);
            var after = restored.GetEdge(id);
            await Assert.That(before.CurveLabel is Circle3d).IsTrue();
            await Assert.That(after.CurveLabel is Circle3d).IsTrue();
            await Assert.That(after.Interval).IsEqualTo(before.Interval);
            await Assert.That((after.StartVertex, after.EndVertex)).IsEqualTo((before.StartVertex, before.EndVertex));
            await Assert.That(restored.GetRadialEdgeUses(id).SequenceEqual(body.GetRadialEdgeUses(id))).IsTrue();
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
            {
                var station = before.Interval.Evaluate(fraction);
                var expected = original.Spline.Evaluate(station);
                await Assert.That(before.Curve.Evaluate(station).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-10);
                await Assert.That(after.Curve.Evaluate(station).OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-10);
            }

            foreach (var use in body.GetRadialEdgeUses(id).ToArray())
            {
                var firstLoop = body.GetFace(use.Face).Loops[use.LoopIndex];
                var secondLoop = restored.GetFace(use.Face).Loops[use.LoopIndex];
                var first = body.GetLoopTrim(new(use.Face, false), firstLoop, use.TrimIndex).ParameterCurve;
                var second = restored.GetLoopTrim(new(use.Face, false), secondLoop, use.TrimIndex).ParameterCurve;
                await Assert.That((second.DomainStart, second.DomainEnd)).IsEqualTo((first.DomainStart, first.DomainEnd));
                foreach (var fraction in new[] { 0d, .5, 1d })
                {
                    var t = double.Lerp(first.DomainStart, first.DomainEnd, fraction);
                    await Assert.That(second.Evaluate(t).OffsetFrom(first.Evaluate(t)).Length).IsLessThanOrEqualTo(1e-10);
                }
            }

            if (encoding != LegacyDatabaseEncoding.Ascii)
                continue;
            var (curveId, carrierOffset) = FindWrittenAsciiCarrier(written, index);
            await Assert.That(curveId).IsEqualTo(index);
            var stored = ReadCircle(written.AsSpan(carrierOffset), encoding);
            await Assert.That(stored.StepDomain).IsEqualTo(original.StepDomain);
            await Assert.That(stored.IsSplineReversed).IsEqualTo(original.IsSplineReversed);
            await Assert.That(stored.PolarConversion!.Knots.SequenceEqual(original.PolarConversion!.Knots)).IsTrue();
            await Assert.That(stored.PolarConversion!.AnglesDegrees.SequenceEqual(original.PolarConversion!.AnglesDegrees)).IsTrue();
            await Assert.That(stored.PolarConversion!.ExactSpans.SequenceEqual(original.PolarConversion!.ExactSpans)).IsTrue();
        }
    }

    /// <summary>Writes the spline after record reconstruction even when the edge keeps a circle label and its clock.</summary>
    [Test]
    public async Task Should_use_the_spline_for_a_reconstructed_circular_edge()
    {
        const LegacyDatabaseEncoding ascii = LegacyDatabaseEncoding.Ascii;
        var (raw, _) = await SolidCoreReference.ReadRecord("legacy_brep_file", "TEDTOOLKIT_LEGACY_BREP_FILE_REFERENCE", "cylinder-binary-file");
        var body = LegacyBrepFileReader.Read(System.Convert.FromHexString(raw.GetString()!), LegacyDatabaseEncoding.BinaryLittleEndian);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var reconstructed = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(reconstructed.GetEdge(new(1)).CurveLabel is Circle3d).IsTrue();
        var output = LegacyBrepFileWriter.Write(reconstructed, ascii);
        var (curveId, offset) = FindWrittenAsciiCarrier(output, 1);
        await Assert.That(curveId).IsEqualTo(1);
        await Assert.That(output.AsSpan(offset).StartsWith("Object Type 14033"u8)).IsTrue();
    }

    private static LegacyConicCurve ReadCircle(ReadOnlySpan<byte> record, LegacyDatabaseEncoding encoding) =>
        LegacyCurveReader.Read(record, 42, encoding).Curve is LegacyConicCurve { Kind: LegacyConicKind.Circle } circle ? circle :
            throw new InvalidDataException("The selected spatial edge does not have a typed circular carrier.");

    private static (int CurveId, int Offset) FindWrittenAsciiCarrier(byte[] data, int edge)
    {
        var text = Encoding.ASCII.GetString(data);
        var edges = text.IndexOf("// Edge Data\n", StringComparison.Ordinal);
        var curves = text.IndexOf("// 3D-Curve Data\n", StringComparison.Ordinal);
        if (edges < 0 || curves <= edges)
            throw new InvalidDataException("The edge and spatial curve tables are absent.");
        var row = Regex.Match(text[edges..curves], $@"(?m)^{edge} +\d+ +\d+ +\d+ +\S+ +(\d+) +");
        if (!row.Success)
            throw new InvalidDataException("The edge row has no spatial curve reference.");
        var id = int.Parse(row.Groups[1].Value, CultureInfo.InvariantCulture);
        var carrier = Regex.Match(text[curves..], $@"(?m)^{id} - 3D-Curve:\r?\n");
        return carrier.Success ? (id, curves + carrier.Index + carrier.Length) :
            throw new InvalidDataException("The referenced spatial curve row is absent.");
    }
}
