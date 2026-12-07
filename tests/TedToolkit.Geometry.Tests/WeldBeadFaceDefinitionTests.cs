using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadFaceDefinitionTests
{
    [Test]
    [Arguments("chord-label")]
    [Arguments("convex-label")]
    [Arguments("concave-label")]
    [Arguments("major-arc-label")]
    public async Task Should_certify_the_native_weld_face_class_and_preserve_it_in_managed_records(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("weld_bead_face_definitions", "TEDTOOLKIT_WELD_BEAD_FACE_DEFINITIONS_REFERENCE", key)).Record;
        var requestedSagitta = input.GetProperty("sagitta").GetDouble();
        var expected = input.GetProperty("result");
        var joint = BrepPlanarWeldBeadTests.LSupport();
        var edge = BrepPlanarWeldBeadTests.FindJoint(joint);
        var created = joint.TryCreatePlanarWeldBeads(edge, ChamferSize.FromSetbacks(4, 4), requestedSagitta, [],
            out var beads, out var failure);
        await Assert.That(created).IsTrue().Because($"{key}: {failure}");
        await Assert.That(beads.Length).IsEqualTo(1);

        var record = BrepConverter.ToRecord(beads[0]);
        var json = JsonSerializer.Serialize(record);
        var stored = record.Faces.Select(face => face.SurfaceLabel).OfType<ExactRoundSurfaceRecord>().Single();
        await Assert.That(stored.Class.ToString()).IsEqualTo(expected.GetProperty("class").GetString());
        await Assert.That(stored.SectionOrder).IsEqualTo(expected.GetProperty("order").GetInt32());
        await Assert.That(stored.NetKind.ToString()).IsEqualTo(expected.GetProperty("net").GetString());
        await Assert.That(stored.Radius).IsEqualTo(expected.GetProperty("radius").GetDouble());
        await Assert.That(stored.Sagitta).IsEqualTo(expected.GetProperty("sagitta").GetDouble());
        var offsets = expected.GetProperty("offsets");
        await Assert.That(Math.Abs(stored.First.CenterOffset)).IsEqualTo(Math.Abs(offsets[0].GetDouble())).Within(1e-10);
        await Assert.That(Math.Abs(stored.Second.CenterOffset)).IsEqualTo(Math.Abs(offsets[1].GetDouble())).Within(1e-10);
        await Assert.That(expected.GetProperty("nativeRecord").GetString()).IsEqualTo(requestedSagitta == 0 ? "ExactRecord" : "Unsupported");
        await Assert.That(json.Contains("\"Sagitta\"", StringComparison.Ordinal)).IsEqualTo(requestedSagitta != 0);

        var roundTripped = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        var exact = ReadExactFace(roundTripped);
        var label = (ExactRoundFaceLabel)exact.SurfaceLabel!;
        await Assert.That(label.Sagitta).IsEqualTo(requestedSagitta);
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(label, exact.Surface)).IsTrue();
        if (requestedSagitta != 0)
            await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(label with { Sagitta = requestedSagitta * .75 }, exact.Surface)).IsFalse();

        var scaled = ReadExactFace(roundTripped.Transform(Transform3d.CreateUniformScale(new(9, 5, 2), 2)));
        var scaledLabel = (ExactRoundFaceLabel)scaled.SurfaceLabel!;
        await Assert.That(scaledLabel.Sagitta).IsEqualTo(requestedSagitta * 2);
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(scaledLabel, scaled.Surface)).IsTrue();
    }

    private static BrepFace ReadExactFace(Brep body) =>
        body.Faces.ToArray().Single(face => face.SurfaceLabel is ExactRoundFaceLabel);
}
