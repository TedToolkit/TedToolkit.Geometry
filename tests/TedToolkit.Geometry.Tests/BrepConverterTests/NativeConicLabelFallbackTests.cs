using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeConicLabelFallbackTests
{
    /// <summary>Replays the pinned native conic-label perturbations on the archived straight cylinder.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_authored_rims_when_only_the_native_conic_labels_are_off_form(bool ellipse)
    {
        // The pinned regression is a radius-two cylinder of height five. This earlier archived
        // native cylinder has height three and gives the same two radius-two rim proofs.
        var (source, observations) = await ReadCylinder();
        var baseline = BrepConverter.FromSolidCoreRecord(source);
        var geometry = JsonNode.Parse(source.GetRawText())!;
        var labels = CircleLabels(geometry);
        await Assert.That(labels.Length).IsEqualTo(2);
        foreach (var label in labels)
        {
            if (!ellipse)
                continue;
            label["kind"] = "ellipse";
            label.Remove("radius");
            label["radii"] = new JsonArray(2d, 2d);
        }
        var correct = BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(geometry));
        await Assert.That(correct.Edges.Count(edge => ellipse ? edge.CurveLabel is EllipseRecord : edge.CurveLabel is CircleRecord))
            .IsEqualTo(2);
        _ = BrepConverter.ToKernel(correct, validateTopology: true);

        const double shiftedRadius = 2 + 1e-9;
        foreach (var label in labels)
        {
            if (ellipse)
                label["radii"] = new JsonArray(shiftedRadius, shiftedRadius);
            else
                label["radius"] = shiftedRadius;
        }

        var imported = BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(geometry));
        var expected = baseline with
        {
            Edges = [.. baseline.Edges.Select(edge => edge.CurveLabel is CircleRecord ? edge with { CurveLabel = null } : edge)],
        };
        var json = JsonSerializer.Serialize(imported);
        await Assert.That(json).IsEqualTo(JsonSerializer.Serialize(expected));
        var restored = JsonSerializer.Deserialize<BrepRecord>(json)!;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Edges.ToArray().Count(edge => edge.Curve is HomogeneousBSplineCurve && edge.CurveLabel is null))
            .IsEqualTo(2);
        var volume = body.GetVolume(1e-9);
        await Assert.That(volume).IsEqualTo(observations["cylinder"][0]).Within(2e-7);
        await Assert.That(volume).IsEqualTo(12 * Math.PI).Within(2e-7);
    }

    /// <summary>Refuses a reversed label chart on the same locus and a malformed frame.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_native_rim_label_with_invalid_traversal_or_frame(bool malformedFrame)
    {
        var (source, _) = await ReadCylinder();
        var geometry = JsonNode.Parse(source.GetRawText())!;
        var label = CircleLabels(geometry)[0];
        var frame = label["frame"]!.AsObject();
        // Reversing Y keeps the exact locus and turns its orientation over, without editing the form.
        frame["y_axis"] = malformedFrame ? new JsonArray(.25, 1d, 0d) : new JsonArray(0d, -1d, 0d);
        if (malformedFrame)
            label["radius"] = 2 + 1e-9;
        var input = JsonSerializer.SerializeToElement(geometry);

        await Assert.That(() => BrepConverter.FromSolidCoreRecord(input)).Throws<InvalidDataException>()
            .WithMessageMatching(malformedFrame ? "*orthonormal axes*" : "*anticlockwise*");
    }

    private static JsonObject[] CircleLabels(JsonNode geometry) => geometry["edges"]!.AsArray()
        .Select(edge => edge!["curve"]!.AsObject())
        .Where(curve => curve["kind"]!.GetValue<string>() == "circle")
        .ToArray();

    private static Task<(JsonElement Record, IReadOnlyDictionary<string, double[]> Observations)> ReadCylinder() =>
        SolidCoreReference.ReadRecord("curved_measure_closure", "TEDTOOLKIT_CURVED_MEASURE_CLOSURE_REFERENCE", "cylinder-record");
}
