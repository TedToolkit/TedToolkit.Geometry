using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeLocalToleranceTests
{
    private const string Fixture = "native_binary_brep";
    private const string Reference = "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE";

    /// <summary>Decodes local bands and derives separate body and incident-edge face minima.</summary>
    [Test]
    public async Task Should_keep_each_native_zone_and_derive_body_and_face_minima()
    {
        var bodyBand = Math.ScaleB(1, -12);
        var edgeBand = Math.ScaleB(1, -13);
        var vertexBand = Math.ScaleB(1, -11);
        var narrowEdgeBand = 3 * Math.ScaleB(1, -15);
        var narrowVertexBand = Math.ScaleB(1, -14);
        var native = await ReadBox(bodyBand, edgeBand, vertexBand);
        var solid = native["solid"]!;
        solid["edges"]![0]!["tolerance"] = narrowEdgeBand;
        solid["vertices"]![0]!["tolerance"] = narrowVertexBand;

        var record = BrepConverter.FromSolidCoreNative(Encode(native));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.Tolerance).IsEqualTo(narrowVertexBand / 2);
        await Assert.That(body.GetEdge(new(0)).Tolerance).IsEqualTo(narrowEdgeBand / 2);
        await Assert.That(body.GetEdge(new(1)).Tolerance).IsEqualTo(edgeBand / 2);
        await Assert.That(body.GetVertex(new(0)).Tolerance).IsEqualTo(narrowVertexBand / 2);
        await Assert.That(body.GetVertex(new(1)).Tolerance).IsEqualTo(vertexBand / 2);
        var face = body.GetFace(new(0));
        await Assert.That(body.GetLoop(face.Loops[0]).Edges.ToArray().Any(use => use.Edge == new BrepEdgeId(0))).IsTrue();
        await Assert.That(face.Tolerance).IsEqualTo(narrowEdgeBand / 2);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(24).Within(1e-8);
    }

    /// <summary>Checks a displaced native corner against one quarter of the serialized vertex band.</summary>
    [Test]
    [Arguments(.75, false)]
    [Arguments(1.0, false)]
    [Arguments(1.5, true)]
    public async Task Should_check_the_vertex_endpoint_gap_against_half_its_decoded_zone(double fraction, bool exceeds)
    {
        var band = Math.ScaleB(1, -14);
        var limit = band / 4;
        var distance = fraction * limit;
        var native = await ReadBox(band, band, band);
        var point = native["solid"]!["vertices"]![0]!["point"]!;
        point[0] = point[0]!.GetValue<double>() + distance;

        var record = BrepConverter.FromSolidCoreNative(Encode(native));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var gaps = body.CheckToleranceGaps();
        var issues = gaps.Issues.ToArray().Where(issue => issue.Vertex == new BrepVertexId(0) &&
            issue.Kind is BrepToleranceGapKind.StartVertexEdge or BrepToleranceGapKind.EndVertexEdge).ToArray();
        await Assert.That(body.GetVertex(new(0)).Tolerance).IsEqualTo(band / 2);
        await Assert.That(gaps.MaximumVertexEdgeGap).IsEqualTo(distance).Within(1e-12);
        await Assert.That(issues.Length > 0).IsEqualTo(exceeds);
        foreach (var issue in issues)
            await Assert.That(issue.Limit).IsEqualTo(limit);
    }

    /// <summary>Checks an offset face against one half of the serialized edge band.</summary>
    [Test]
    [Arguments(.75, false)]
    [Arguments(1.0, false)]
    [Arguments(1.5, true)]
    public async Task Should_check_the_edge_face_gap_against_its_decoded_zone(double fraction, bool exceeds)
    {
        var band = Math.ScaleB(1, -14);
        var limit = band / 2;
        var distance = fraction * limit;
        var native = await ReadBox(band, band, 8 * band);
        var plane = native["solid"]!["faces"]![0]!["surface"]!;
        var u = plane["u_axis"]!;
        var v = plane["v_axis"]!;
        var axis = Enumerable.Range(0, 3).Single(i => u[i]!.GetValue<double>() == 0 && v[i]!.GetValue<double>() == 0);
        var origin = plane["origin"]!;
        origin[axis] = origin[axis]!.GetValue<double>() + distance;

        var record = BrepConverter.FromSolidCoreNative(Encode(native));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var gaps = body.CheckToleranceGaps();
        var issues = gaps.Issues.ToArray().Where(issue => issue.Kind == BrepToleranceGapKind.EdgeFace &&
            issue.Occurrence.Face == new BrepFaceId(0)).ToArray();
        await Assert.That(body.GetEdge(new(0)).Tolerance).IsEqualTo(limit);
        await Assert.That(gaps.MaximumEdgeFaceGap).IsEqualTo(distance).Within(1e-12);
        await Assert.That(issues.Length > 0).IsEqualTo(exceeds);
        foreach (var issue in issues)
            await Assert.That(issue.Limit).IsEqualTo(limit);
    }

    /// <summary>Accepts the native band limit and the smallest band whose half is positive.</summary>
    [Test]
    public async Task Should_keep_the_inclusive_native_band_limits()
    {
        var smallestBand = 2 * double.Epsilon;
        var native = await ReadBox(1000, 1000, 1000);
        native["solid"]!["vertices"]![0]!["tolerance"] = smallestBand;

        var record = BrepConverter.FromSolidCoreNative(Encode(native));
        await Assert.That(record.Tolerance).IsEqualTo(double.Epsilon);
        await Assert.That(record.Edges[0].Tolerance).IsEqualTo(500);
        await Assert.That(record.Vertices[0].Tolerance).IsEqualTo(double.Epsilon);
        await Assert.That(record.Faces[0].Tolerance).IsEqualTo(500);
    }

    /// <summary>Refuses zero, underflowed, out-of-range, or absent topology bands at native import.</summary>
    [Test]
    [Arguments("body", "0.0")]
    [Arguments("edges", "5e-324")]
    [Arguments("vertices", "1000.0000000000001")]
    [Arguments("edges", "-1.0")]
    [Arguments("vertices", "missing")]
    public async Task Should_refuse_invalid_native_topology_bands(string table, string token)
    {
        var native = await ReadBox(2e-5, 2e-5, 2e-5);
        var solid = native["solid"]!;
        var owner = (table == "body" ? solid : solid[table]![0]!).AsObject();
        if (token == "missing")
            owner.Remove("tolerance");
        else
            owner["tolerance"] = JsonNode.Parse(token);

        if (table == "body")
        {
            await Assert.That(() => Encode(native)).Throws<InvalidDataException>();
            return;
        }

        var file = Encode(native);
        await Assert.That(() => BrepConverter.FromSolidCoreNative(file)).Throws<InvalidDataException>();
    }

    private static async Task<JsonNode> ReadBox(double bodyBand, double edgeBand, double vertexBand)
    {
        var (wire, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, "box-wire");
        var file = SolidCoreNativeBrepFile.Decode(System.Convert.FromHexString(wire.GetString()!));
        var native = JsonNode.Parse(file.Payload.GetRawText())!;
        var solid = native["solid"]!;
        solid["tolerance"] = bodyBand;
        foreach (var edge in solid["edges"]!.AsArray())
            edge!["tolerance"] = edgeBand;
        foreach (var vertex in solid["vertices"]!.AsArray())
            vertex!["tolerance"] = vertexBand;
        return native;
    }

    private static SolidCoreNativeBrepFile Encode(JsonNode native)
    {
        var file = SolidCoreNativeBrepFile.FromPayload(JsonSerializer.SerializeToElement(native));
        return SolidCoreNativeBrepFile.Decode(file.Encode());
    }
}
