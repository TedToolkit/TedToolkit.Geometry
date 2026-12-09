// Adapts solidcore-record/src/brep/part.rs::region_contacts using a pinned native contact body.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class MaterialContactCarrierIdentityTests
{
    private const int FirstEdge = 2;
    private const int SecondEdge = 16;

    /// <summary>Distinguishes native carrier types and bases that have identical bounded spline geometry.</summary>
    [Test]
    [Arguments(true, true, false, MaterialContactKind.Edge)]
    [Arguments(false, false, false, MaterialContactKind.Edge)]
    [Arguments(true, false, false, MaterialContactKind.Vertex)]
    [Arguments(true, true, true, MaterialContactKind.Vertex)]
    public async Task Should_match_copied_edges_only_when_the_native_carriers_match(
        bool firstBare, bool secondBare, bool aliasDifferentBases, MaterialContactKind expected)
    {
        var end = aliasDifferentBases ? .5 : 2;
        // At parameter .5 the extra ULP is rounded away by the imported line's endpoint evaluation.
        var secondBasisX = aliasDifferentBases ? Math.BitIncrement(2d) : 2;
        var raw = await CreateRetimedNativeBody(firstBare, secondBare, end, secondBasisX);
        var rawEdges = raw.GetProperty("edges");
        var record = BrepConverter.FromSolidCoreRecord(raw);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var first = record.Edges[FirstEdge];
        var second = record.Edges[SecondEdge];
        var firstSpline = (SplineCurveRecord)first.Curve;
        var secondSpline = (SplineCurveRecord)second.Curve;
        var body = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(JsonElement.DeepEquals(rawEdges[FirstEdge].GetProperty("curve"),
            rawEdges[SecondEdge].GetProperty("curve"))).IsEqualTo(expected == MaterialContactKind.Edge);
        await Assert.That((first.Start, first.End)).IsEqualTo((0d, end));
        await Assert.That((second.Start, second.End)).IsEqualTo((0d, end));
        await Assert.That((firstSpline.Degree, secondSpline.Degree)).IsEqualTo((1, 1));
        await Assert.That(firstSpline.Weights.IsDefaultOrEmpty && secondSpline.Weights.IsDefaultOrEmpty).IsTrue();
        await Assert.That(firstSpline.Controls.SequenceEqual([new Coordinate3(2, 2, 0), new Coordinate3(2, 2, 2)])).IsTrue();
        await Assert.That(firstSpline.Controls.SequenceEqual(secondSpline.Controls)).IsTrue();
        await Assert.That(firstSpline.Knots.SequenceEqual([0d, 0d, end, end])).IsTrue();
        await Assert.That(firstSpline.Knots.SequenceEqual(secondSpline.Knots)).IsTrue();
        await CheckMarker(first, firstBare, 2, end);
        await CheckMarker(second, secondBare, secondBasisX, end);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((12, 24, 16));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(Math.Abs(body.GetSurfaceArea(1e-8) - 48)).IsLessThan(1e-9);
        await Assert.That(Math.Abs(body.GetVolume(1e-8) - 16)).IsLessThan(1e-9);
        await CheckContact(record, expected);
    }

    /// <summary>Preserves portable comparisons and refuses to equate a missing bare-line basis with a known basis.</summary>
    [Test]
    public async Task Should_match_legacy_and_stale_forms_without_bridging_known_bases()
    {
        var bare = BrepConverter.FromSolidCoreRecord(await CreateRetimedNativeBody(true, true, 2, 2));
        var marker = bare.Edges[FirstEdge].NativeCarrier!;
        var withoutBasis = marker with { BareLineBasis = null };
        var incompatibleBasis = marker with { BareLineBasis = new SegmentRecord(new(2, 2, 0), new(3, 2, 1)) };
        var bothUnknown = WithMarker(WithMarker(bare, FirstEdge, withoutBasis), SecondEdge, incompatibleBasis);

        var spline = BrepConverter.FromSolidCoreRecord(await CreateRetimedNativeBody(false, false, 2, 2));
        var fingerprint = marker.FormFingerprint;
        var stale = marker with { FormFingerprint = (fingerprint[0] == '0' ? "1" : "0") + fingerprint[1..] };

        await CheckContact(WithMarker(bare, SecondEdge, withoutBasis), MaterialContactKind.Vertex);
        await CheckContact(bothUnknown, MaterialContactKind.Edge);
        await CheckContact(WithMarker(spline, SecondEdge, stale), MaterialContactKind.Edge);
        await CheckContact(WithMarker(spline, SecondEdge, null), MaterialContactKind.Edge);
    }

    private static async Task CheckMarker(EdgeRecord edge, bool bare, double basisEndX, double end)
    {
        var native = edge.NativeCarrier ?? throw new InvalidOperationException("The imported edge has no native carrier.");
        await Assert.That(edge.CurveLabel).IsNull();
        await Assert.That(native.Kind).IsEqualTo(bare ? NativeEdgeCarrierKind.BareLine : NativeEdgeCarrierKind.Spline);
        if (bare)
            await Assert.That(native.BareLineBasis).IsEqualTo(new SegmentRecord(new(2, 2, 0), new(basisEndX, 2, 2 / end)));
        else
            await Assert.That(native.BareLineBasis).IsNull();
    }

    private static async Task CheckContact(BrepRecord record, MaterialContactKind expected)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.GetMaterialRegionIndices().SequenceEqual([1, 2])).IsTrue();
        var actual = record.GetMaterialRegionContacts();
        await Assert.That(actual.Length).IsEqualTo(1);
        await Assert.That(actual[0]).IsEqualTo(new MaterialRegionContact(1, 2, expected));
    }

    private static BrepRecord WithMarker(BrepRecord record, int edge, NativeEdgeCarrierRecord? marker) =>
        record with { Edges = record.Edges.SetItem(edge, record.Edges[edge] with { NativeCarrier = marker }) };

    private static async Task<JsonElement> CreateRetimedNativeBody(bool firstBare, bool secondBare, double end, double secondBasisX)
    {
        var (raw, _) = await SolidCoreReference.ReadRecord("record_queries", "TEDTOOLKIT_RECORD_QUERIES_REFERENCE", "copied-edge-body");
        var solid = JsonNode.Parse(raw.GetRawText())!.AsObject();
        SetCarrier(solid, FirstEdge, firstBare, end, 2);
        SetCarrier(solid, SecondEdge, secondBare, end, secondBasisX);
        return JsonSerializer.SerializeToElement(solid);
    }

    private static void SetCarrier(JsonObject solid, int edgeId, bool bare, double end, double basisEndX)
    {
        var edge = solid["edges"]![edgeId]!.AsObject();
        if (edge["curve"]!["kind"]!.GetValue<string>() != "line" || edge["curve"]!["start"]![2]!.GetValue<double>() != 0 ||
            edge["curve"]!["end"]![2]!.GetValue<double>() != 2)
            throw new InvalidDataException($"Native edge {edgeId} is not the expected copied line.");

        edge["interval"] = new JsonArray(0d, end);
        edge["curve"] = bare
            ? new JsonObject { ["kind"] = "line", ["start"] = Point(2, 2, 0), ["end"] = Point(basisEndX, 2, 2 / end) }
            : new JsonObject { ["kind"] = "spline", ["knots"] = Knots(end), ["points"] = new JsonArray(Point(2, 2, 0), Point(2, 2, 2)) };

        var count = 0;
        foreach (var face in solid["faces"]!.AsArray())
        foreach (var loop in face!["loops"]!.AsArray())
        foreach (var use in loop!["edges"]!.AsArray())
        {
            if (use!["edge"]!.GetValue<int>() != edgeId)
                continue;
            if (use["pcurve"]!["kind"]!.GetValue<string>() != "spline" || use["pcurve"]!["knots"]!.AsArray().Count != 4)
                throw new InvalidDataException($"Native edge {edgeId} has an unexpected trim.");
            use["pcurve"]!["knots"] = Knots(end);
            count++;
        }
        if (count != 2)
            throw new InvalidDataException($"Native edge {edgeId} does not have two trim uses.");
    }

    private static JsonArray Knots(double end) => new(0d, 0d, end, end);

    private static JsonArray Point(double x, double y, double z) => new(x, y, z);
}
