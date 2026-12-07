using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PointPickTests
{
    private const string Fixture = "point_picks";
    private const string Reference = "TEDTOOLKIT_POINT_PICKS_REFERENCE";

    [Test]
    public async Task Should_pick_edges_and_vertices_with_the_native_reach_and_first_miss_rules()
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "box");
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record);
        await Assert.That(body.Tolerance).IsEqualTo(Brep.DefaultTolerance);

        foreach (var (key, points, reach) in new (string, Point3d[], double)[]
        {
            ("edges-repeat", [new(5, 0, 0), new(5, 0, 0)], .1),
            ("edges-ambiguous", [new(5, 0, 0), new(10, 20, 30)], .1),
            ("edges-miss", [new(5, 0, 0), new(5, -5, 0)], 1),
            ("edge-exact-reach", [new(5, -5, 0)], 5),
            ("edge-tight-pair", [new(.01, .01008, 0)], .02),
            ("edges-empty", [], .1),
        })
        {
            await Compare(body.PickEdges(points, reach), native[key], id => id.Index);
            await Compare(BrepOperations.PickEdges(record, points, reach), native[key], id => id.Index);
        }

        foreach (var (key, points, reach) in new (string, Point3d[], double)[]
        {
            ("vertices-corners", [new(10, 20, 30), default], .1),
            ("vertices-ambiguous", [default, new(5, 0, 0)], 6),
            ("vertices-miss", [new(5, 0, 0)], 1),
            ("vertex-tight-pair", [new(5.00003, 0, 0)], 6),
        })
        {
            await Compare(body.PickVertices(points, reach), native[key], id => id.Index);
            await Compare(BrepOperations.PickVertices(record, points, reach), native[key], id => id.Index);
        }

        await Assert.That(native["invalid-picks"].Single()).IsEqualTo(1);
        foreach (var reach in new[] { 0, -1, 1e6, double.NaN, double.PositiveInfinity })
        {
            Action invalidEdge = () => body.PickEdges([default], reach);
            Action invalidVertex = () => body.PickVertices([default], reach);
            await Assert.That(invalidEdge).Throws<ArgumentOutOfRangeException>();
            await Assert.That(invalidVertex).Throws<ArgumentOutOfRangeException>();
        }
        Action invalidPoint = () => body.PickEdges([new(5, 0, 0), new(double.NaN, 0, 0)], .1);
        Action invalidFacePoint = () => body.FindFaceAt(new(0, double.PositiveInfinity, 0), .1);
        await Assert.That(invalidPoint).Throws<ArgumentException>();
        await Assert.That(invalidFacePoint).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_the_model_tolerance_through_record_exchange_and_copy()
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "custom");
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record);
        await Assert.That(body.Tolerance).IsEqualTo(.001);
        var saved = BrepConverter.ToRecord(body.Copy());
        await Assert.That(saved.Tolerance).IsEqualTo(body.Tolerance);
        var json = JsonSerializer.Serialize(saved);
        var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!);
        var legacy = JsonNode.Parse(json)!.AsObject();
        legacy.Remove(nameof(BrepRecord.Tolerance));
        var legacyBody = BrepConverter.ToKernel(legacy.Deserialize<BrepRecord>()!);
        await Assert.That(legacyBody.Tolerance).IsEqualTo(Brep.DefaultTolerance);
        await Assert.That(BrepConverter.ToRecord(legacyBody).Tolerance).IsNull();
        var zero = BrepConverter.ToRecord(body.WithTolerance(0));
        var zeroJson = JsonSerializer.Serialize(zero);
        await Assert.That(BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(zeroJson)!).Tolerance).IsEqualTo(0d);
        await Compare(restored.PickEdges([new(.01, .01008, 0)], .02), native["custom-edge-ambiguity"], id => id.Index);
        await Compare(restored.PickEdges([new(.01, .01008, 0)], .01005), native["custom-edge-one-reached"], id => id.Index);
        await Compare(restored.PickVertices([new(5.00003, 0, 0)], 6), native["custom-vertex-ambiguity"], id => id.Index);
        await Compare(restored.PickVertices([new(5.0006, 0, 0)], 6), native["custom-vertex-outside-ambiguity"], id => id.Index);
        var adjusted = restored.WithTolerance(Brep.DefaultTolerance).Translate(new(1, 0, 0));
        await Assert.That(adjusted.Tolerance).IsEqualTo(Brep.DefaultTolerance);
        await Assert.That(adjusted.PickVertices([new(6.00003, 0, 0)], 6).Miss.HasValue).IsFalse();
        Action invalidBodyTolerance = () => BrepConverter.ToKernel(saved with { Tolerance = double.NaN });
        await Assert.That(invalidBodyTolerance).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("box")]
    [Arguments("cylinder")]
    public async Task Should_pick_a_classified_face_and_exclude_its_edge_or_vertex(string name)
    {
        var (source, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, name);
        var record = SolidCoreBrepReference.Read(source);
        var body = BrepConverter.ToKernel(record);
        if (name == "cylinder")
            await Compare(body.PickEdges([new(0, 3, 7)], .01), native["cylinder-rim"], id => id.Index);
        var cases = name == "box" ? new (string, Point3d)[]
        {
            ("face-interior", new(4, 12, 30)), ("face-within", new(4, 12, 30.005)),
            ("face-outside", new(4, 12, 30.02)), ("face-just-outside", new(4, 12, 30.010001)),
            ("face-on-edge", new(0, 12, 30)), ("face-on-vertex", new(10, 20, 30)), ("face-in-solid", new(4, 12, 15)),
        } :
        [
            ("cylinder-face", new(0, 3, 2.5)), ("cylinder-rim-face", new(0, 3, 7)), ("cylinder-cap", new(.5, .5, 7)),
        ];
        foreach (var (key, point) in cases)
        {
            var expected = (int)native[key].Single();
            await Assert.That(body.FindFaceAt(point, .01)?.Index ?? -1).IsEqualTo(expected).Because(key);
            await Assert.That(BrepOperations.FindFaceAt(record, point, .01)?.Index ?? -1).IsEqualTo(expected);
        }
    }

    private static async Task Compare<TId>(BrepPointPickResult<TId> result, double[] expected, Func<TId, int> index)
        where TId : struct
    {
        if (expected[0] == 0)
        {
            await Assert.That(result.Miss.HasValue).IsFalse();
            var actual = string.Join(",", result.Picked.Select(index));
            await Assert.That(actual).IsEqualTo(string.Join(",", expected.Skip(1).Select(value => (int)value)));
            return;
        }

        var reason = expected[0] == 1 ? BrepPointPickFailure.OutOfReach : BrepPointPickFailure.Ambiguous;
        await Assert.That(result.Miss).IsEqualTo(new BrepPointPickMiss((int)expected[1], reason));
        await Assert.That(result.Picked.IsEmpty).IsTrue();
    }
}
