// Adapts solidcore-convert/tests/brep.rs::a_pcurve_support_may_extend_past_its_edge_interval.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeExtendedTrimImportTests
{
    private const double Clock = 1_073_741_824;

    /// <summary>Keeps both authored UV splines and uses the edge's absolute clock for their forward and reversed lifts.</summary>
    [Test]
    public async Task Should_use_the_edge_clock_within_a_wider_native_pcurve_support()
    {
        var (file, original) = await ReadBox();
        var rawEdge = file.Solid.GetProperty("edges")[0];
        foreach (var rawUse in rawEdge.GetProperty("uses").EnumerateArray())
            await Assert.That(ReadTrim(original, rawUse).ParameterInterval).IsNull();

        // Both differences are inside the pinned topology.rs allowance of 1e-9*(Clock+1).
        var changed = Reclock(file, Clock - .25, Clock + 1.25);
        var result = BrepConverter.FromSolidCoreNative(changed);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);

        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(24d).Within(1e-8);
        await Assert.That(body.GetEdge(new(0)).Interval).IsEqualTo(new ParameterInterval(Clock, Clock + 1));
        var preserved = BrepConverter.ToRecord(body);
        foreach (var rawUse in rawEdge.GetProperty("uses").EnumerateArray())
        {
            var face = rawUse.GetProperty("face").GetInt32();
            var loop = rawUse.GetProperty("loop").GetInt32();
            var position = rawUse.GetProperty("position").GetInt32();
            var trim = ReadTrim(result, rawUse);
            await Assert.That(trim.Edge).IsEqualTo(0);
            await Assert.That(trim.IsReversed).IsEqualTo(rawUse.GetProperty("upper").GetBoolean());
            await Assert.That(trim.ParameterInterval).IsEqualTo(new TrimIntervalRecord(Clock, Clock + 1));
            await Assert.That(((UvCurveRecord)trim.ParameterCurve).GetParameterDomain())
                .IsEqualTo(new TrimIntervalRecord(Clock - .25, Clock + 1.25));
            if (face == 0)
            {
                var polynomial = (SplineCurve2dRecord)trim.ParameterCurve;
                await Assert.That(polynomial.Controls.SequenceEqual(new Coordinate2[] { new(-1, 0), new(5, 0) })).IsTrue();
            }
            else
            {
                var rational = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
                await Assert.That(rational.Controls.SequenceEqual(new HomogeneousCoordinate2[]
                    { new(new(-2, 6), 2), new(new(10, 6), 2) })).IsTrue();
            }

            var loopId = result.Faces[face].Loops[loop];
            var kernelTrim = body.GetLoopTrim(new(new(face), false), new(loopId), position);
            var edgeUse = new BrepEdgeUse(new(0), kernelTrim.IsReversed, kernelTrim.ParameterCurve);
            var plane = body.GetFace(new(face)).Plane!;
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
            {
                var uv = body.EvaluateParameterTrim(kernelTrim, fraction);
                var actual = plane.Evaluate(uv.X, uv.Y);
                var expected = body.EvaluateEdgeUse(edgeUse, fraction);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-12);
            }
        }

        // Kernel projection back to Record also retains both wider natural domains and their windows.
        var bounded = preserved.Loops.SelectMany(loop => loop.Trims).Where(trim => trim.ParameterInterval.HasValue).ToArray();
        await Assert.That(bounded.Length).IsEqualTo(2);
        foreach (var trim in bounded)
        {
            await Assert.That(trim.ParameterInterval).IsEqualTo(new TrimIntervalRecord(Clock, Clock + 1));
            await Assert.That(((UvCurveRecord)trim.ParameterCurve).GetParameterDomain())
                .IsEqualTo(new TrimIntervalRecord(Clock - .25, Clock + 1.25));
        }
    }

    /// <summary>Leaves a rounding-admitted UV support alone when it does not contain both edge endpoints.</summary>
    [Test]
    public async Task Should_keep_existing_trim_when_its_support_does_not_cover_the_edge()
    {
        var (file, _) = await ReadBox();
        var result = BrepConverter.FromSolidCoreNative(Reclock(file, Clock + .25, Clock + 1.25));

        result.ValidateTopology(requireMatchingTrimParameters: true);
        foreach (var use in file.Solid.GetProperty("edges")[0].GetProperty("uses").EnumerateArray())
        {
            var trim = ReadTrim(result, use);
            await Assert.That(trim.ParameterInterval).IsNull();
            await Assert.That(((UvCurveRecord)trim.ParameterCurve).GetParameterDomain())
                .IsEqualTo(new TrimIntervalRecord(Clock + .25, Clock + 1.25));
        }
    }

    /// <summary>Refuses an authored UV interval farther from the edge clock than the native record permits.</summary>
    [Test]
    public async Task Should_refuse_native_pcurve_support_past_the_existing_interval_allowance()
    {
        var (file, _) = await ReadBox();
        var changed = Reclock(file, Clock - 2, Clock + 3);

        await Assert.That(() => BrepConverter.FromSolidCoreNative(changed)).Throws<InvalidDataException>();
    }

    private static async Task<(SolidCoreNativeBrepFile File, BrepRecord Record)> ReadBox()
    {
        var (wire, _) = await SolidCoreReference.ReadRecord("native_binary_brep", "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE", "box-wire");
        var file = SolidCoreNativeBrepFile.Decode(System.Convert.FromHexString(wire.GetString()!));
        return (file, BrepConverter.FromSolidCoreNative(file));
    }

    private static TrimRecord ReadTrim(BrepRecord record, JsonElement use)
    {
        var face = use.GetProperty("face").GetInt32();
        var loop = use.GetProperty("loop").GetInt32();
        var position = use.GetProperty("position").GetInt32();
        return record.Loops[record.Faces[face].Loops[loop]].Trims[position];
    }

    private static SolidCoreNativeBrepFile Reclock(SolidCoreNativeBrepFile source, double low, double high)
    {
        var payload = JsonNode.Parse(source.Payload.GetRawText())!;
        var solid = payload["solid"]!;
        var edge = solid["edges"]![0]!;
        var line = edge["curve"]!;
        edge["curve"] = new JsonObject
        {
            ["kind"] = "spline",
            ["knots"] = new JsonArray(Clock, Clock, Clock + 1, Clock + 1),
            ["points"] = new JsonArray(line["start"]!.DeepClone(), line["end"]!.DeepClone()),
        };
        edge["interval"] = new JsonArray(Clock, Clock + 1);
        foreach (var item in edge["uses"]!.AsArray())
        {
            var use = item!;
            var face = use["face"]!.GetValue<int>();
            var loop = use["loop"]!.GetValue<int>();
            var position = use["position"]!.GetValue<int>();
            var trim = solid["faces"]![face]!["loops"]![loop]!["edges"]![position]!;
            var uv = trim["pcurve"]!["points"]!.AsArray();
            var start = uv[0]![0]!.GetValue<double>();
            var end = uv[1]![0]!.GetValue<double>();
            var v = uv[0]![1]!.GetValue<double>();
            var u0 = start + (end - start) * (low - Clock);
            var u1 = start + (end - start) * (high - Clock);
            var pcurve = new JsonObject { ["knots"] = new JsonArray(low, low, high, high) };
            if (face == 0)
            {
                pcurve["kind"] = "spline";
                pcurve["points"] = new JsonArray(new JsonArray(u0, v), new JsonArray(u1, v));
            }
            else
            {
                pcurve["kind"] = "rational_spline";
                pcurve["homogeneous"] = new JsonArray(new JsonArray(2 * u0, 2 * v, 2), new JsonArray(2 * u1, 2 * v, 2));
            }
            trim["pcurve"] = pcurve;
        }
        return SolidCoreNativeBrepFile.FromPayload(JsonSerializer.SerializeToElement(payload));
    }
}
