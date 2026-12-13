using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class StraightWeldBeadTests
{
    /// <summary>Verifies the native straight weld measures, cap topology and portable flat face definition.</summary>
    [Test]
    [Arguments("flat-asymmetric-weld")]
    [Arguments("convex-weld")]
    [Arguments("concave-weld")]
    [Arguments("overhanging-weld-face")]
    [Arguments("two-disjoint-spans")]
    [Arguments("touching-spans-merged")]
    [Arguments("overlapping-spans")]
    [Arguments("sagitta-past-limit")]
    public async Task Should_match_the_native_exact_weld_sweep_measures_and_caps(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("weld_bead_straight_solids", "TEDTOOLKIT_WELD_BEAD_STRAIGHT_SOLIDS_REFERENCE", key)).Record;
        var legs = input.GetProperty("legs");
        var sizes = new SetbackChamferRecord(legs[0].GetDouble(), legs[1].GetDouble(), Math.PI / 2);
        var sagitta = input.GetProperty("sagitta").GetDouble();
        var spans = input.GetProperty("spans").EnumerateArray().Select(span => new WeldBeadSpan(span[0].GetDouble(), span[1].GetDouble())).ToArray();
        var accepted = WeldBeadOperations.TryCreateStraightSolids(Point(input.GetProperty("start")), Point(input.GetProperty("end")),
            Point(input.GetProperty("support1")), Point(input.GetProperty("support2")), sizes,
            sagitta, spans, out var records, out var failure);
        var expected = input.GetProperty("result");
        await Assert.That(accepted).IsEqualTo(expected.TryGetProperty("beads", out var native)).Because(key);
        if (!accepted)
        {
            await Assert.That(records.IsEmpty).IsTrue();
            await Assert.That(failure.Reason).IsEqualTo(key == "overlapping-spans"
                ? StraightWeldBeadRefusal.Spans : StraightWeldBeadRefusal.Section).Because(key);
            if (expected.TryGetProperty("fit", out var fit) && fit.ValueKind != JsonValueKind.Null)
            {
                await Assert.That(failure.SectionFailure.SuggestedMagnitude.HasValue).IsTrue();
                await Check(failure.SectionFailure.SuggestedMagnitude.GetValueOrDefault(), fit);
            }
            return;
        }
        await Assert.That(records.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < records.Length; i++)
        {
            var record = records[i];
            if (sagitta == 0)
            {
                record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
                record.ValidateTopology(requireMatchingTrimParameters: true);
                var definition = record.Faces.Select(face => face.SurfaceLabel).OfType<ExactRoundSurfaceRecord>().Single();
                await Assert.That(definition.Class).IsEqualTo(ExactRoundClassRecord.Chord);
                await Assert.That(definition.NetKind).IsEqualTo(ExactRoundNetKindRecord.Plane);
                await Assert.That((definition.Radius, definition.SectionOrder, definition.Sagitta)).IsEqualTo((0d, 0, 0d));
                await Assert.That(definition.Chamfer == sizes).IsTrue();
                // The saved straight joint is a right angle, so the opposite setback gives each normal offset.
                await Assert.That(Math.Abs(definition.First.CenterOffset)).IsEqualTo(sizes.SecondDistance).Within(1e-12);
                await Assert.That(Math.Abs(definition.Second.CenterOffset)).IsEqualTo(sizes.FirstDistance).Within(1e-12);
            }
            var body = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(body.IsManifoldSolid).IsEqualTo(native[i].GetProperty("closed").GetBoolean());
            await Assert.That(body.Faces.Length).IsEqualTo(native[i].GetProperty("faces").GetInt32());
            await Check(body.GetVolume(1e-8), native[i].GetProperty("volume"));
            await Check(body.GetSurfaceArea(1e-8), native[i].GetProperty("area"));
        }
    }

    /// <summary>Certifies the translated oblique chord and retains directed support offsets through Record exchange.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_keep_a_flat_chord_definition_when_the_translated_oblique_joint_or_its_supports_are_reversed(
        bool reverseJoint, bool swapSupports)
    {
        Coordinate3 start = new(.1, .2, .3), end = new(.12, .23, .3);
        Coordinate3 alongPlane = new(.03, -.02, 0), vertical = new(0, 0, 1);
        if (reverseJoint)
            (start, end) = (end, start);
        var (first, second) = swapSupports ? (vertical, alongPlane) : (alongPlane, vertical);
        var sizes = swapSupports ? new SetbackChamferRecord(5, 3, Math.PI / 2) : new SetbackChamferRecord(3, 5, Math.PI / 2);

        var accepted = WeldBeadOperations.TryCreateStraightSolids(start, end, first, second, sizes, 0, [], out var beads, out var failure);

        await Assert.That(accepted).IsTrue().Because(failure.ToString());
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(beads.Single()))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var chord = body.Faces.ToArray().Single(face => face.SurfaceLabel is ExactRoundFaceLabel);
        var label = (ExactRoundFaceLabel)chord.SurfaceLabel!;
        var sign = reverseJoint != swapSupports ? 1 : -1;
        await Assert.That(label.First.CenterOffset).IsEqualTo(sign * sizes.SecondDistance).Within(1e-12);
        await Assert.That(label.Second.CenterOffset).IsEqualTo(-sign * sizes.FirstDistance).Within(1e-12);
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(label, chord.NurbsForm)).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var expectedVolume = .5 * 3 * 5 * double.Hypot(end.X - start.X, end.Y - start.Y);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-7);
    }

    private static Coordinate3 Point(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble(), value[2].GetDouble());

    private static async Task Check(double actual, JsonElement expected)
    {
        var value = expected.GetDouble();
        await Assert.That(actual).IsEqualTo(value).Within(1e-7 * Math.Max(1, Math.Abs(value)));
    }
}
