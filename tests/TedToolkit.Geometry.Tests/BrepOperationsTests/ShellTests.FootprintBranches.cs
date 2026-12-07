using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    [Test]
    [Arguments("square-pin", "thin_feature_shells", "TEDTOOLKIT_THIN_FEATURE_SHELLS_REFERENCE")]
    [Arguments("round-pin", "thin_feature_shells", "TEDTOOLKIT_THIN_FEATURE_SHELLS_REFERENCE")]
    [Arguments("two-pins", "thin_feature_shells", "TEDTOOLKIT_THIN_FEATURE_SHELLS_REFERENCE")]
    [Arguments("mixed-pins", "thin_feature_shells", "TEDTOOLKIT_THIN_FEATURE_SHELLS_REFERENCE")]
    [Arguments("low-pad", "thin_feature_shells", "TEDTOOLKIT_THIN_FEATURE_SHELLS_REFERENCE")]
    [Arguments("thick-pin", "thin_feature_shells", "TEDTOOLKIT_THIN_FEATURE_SHELLS_REFERENCE")]
    [Arguments("thick-round", "curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE")]
    [Arguments("shallow-round", "curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE")]
    [Arguments("taper-round", "curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE")]
    [Arguments("two-round", "curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE")]
    [Arguments("mixed-cavities", "curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE")]
    [Arguments("taper-apex", "curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE")]
    [Arguments("root-collapse", "curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE")]
    [Arguments("widen-solo", "pinched_curved_shells", "TEDTOOLKIT_PINCHED_CURVED_SHELLS_REFERENCE")]
    [Arguments("widen-steep", "pinched_curved_shells", "TEDTOOLKIT_PINCHED_CURVED_SHELLS_REFERENCE")]
    [Arguments("widen-with-pin", "pinched_curved_shells", "TEDTOOLKIT_PINCHED_CURVED_SHELLS_REFERENCE")]
    [Arguments("widen-with-boss", "pinched_curved_shells", "TEDTOOLKIT_PINCHED_CURVED_SHELLS_REFERENCE")]
    [Arguments("two-widen", "pinched_curved_shells", "TEDTOOLKIT_PINCHED_CURVED_SHELLS_REFERENCE")]
    [Arguments("widen-overhang", "pinched_curved_shells", "TEDTOOLKIT_PINCHED_CURVED_SHELLS_REFERENCE")]
    public async Task Should_follow_original_faces_and_edges_through_a_footprint_shell(string scenario, string fixture, string variable)
    {
        var (record, native) = await SolidCoreReference.ReadRecord(fixture, variable, $"{scenario}-stock");
        var source = SolidCoreBrepReference.Read(record);
        var result = BrepOperations.ShellWithHistory(source, -3);
        var history = result.History;
        history.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(source, -3)));
        var geometry = native[scenario];
        var expected = native[$"history-{scenario}"];
        await Assert.That(history.Faces.Length).IsEqualTo((int)geometry[1]);
        await Assert.That(history.Edges.Length).IsEqualTo((int)geometry[2]);
        await Assert.That(BrepOperations.Measure(result.Body, 1e-8).Volume).IsEqualTo(expected[0]).Within(1e-3);
        var kept = history.Faces.Where(face => face.Change == BrepHistoryChange.Kept).Select(face => face.Origins.Single()).ToArray();
        var copies = history.Faces.Where(face => face.Change == BrepHistoryChange.Generated).Select(face => face.Origins.Single()).ToArray();
        await Assert.That(kept.Length).IsEqualTo((int)expected[3]);
        await Assert.That(copies.Length).IsEqualTo((int)expected[5]);
        await Assert.That(kept.Order().SequenceEqual(Enumerable.Range(0, source.Faces.Length)
            .Select(i => BrepHistoryFaceOrigin.Face(0, i)))).IsTrue();
        await Assert.That(copies.All(origin => origin.Kind == BrepHistoryFaceOriginKind.Offset)).IsTrue();

        var original = BrepConverter.ToKernel(source);
        var multiplicities = new int[source.Edges.Length];
        foreach (var edge in history.Edges)
        {
            var origin = (BrepHistoryEdgeOrigin.Edge)edge.Origins.Single();
            multiplicities[origin.EdgeIndex]++;
            var adjacent = edge.Faces.Select(i => history.Faces[i].Origins.Single().Index).Order();
            var sourceUses = original.GetRadialEdgeUses(new(origin.EdgeIndex));
            await Assert.That(adjacent.SequenceEqual(sourceUses.ToArray().Select(use => use.Face.Index).Distinct().Order())).IsTrue();
        }
        Array.Sort(multiplicities);
        var expectedEdges = expected[9..].Select(value => (int)value).ToArray();
        // Native thin-feature cleanup removes one extra tagged edge in each circular-pin case.
        if (scenario is "round-pin" or "mixed-pins")
            expectedEdges[Array.IndexOf(expectedEdges, 2)] = 1;
        await Assert.That(multiplicities.SequenceEqual(expectedEdges)).IsTrue()
            .Because($"{scenario}: expected [{string.Join(", ", expectedEdges)}], observed [{string.Join(", ", multiplicities)}]");
    }

    /// <summary>Compares solid thin branches and connected cavity extensions on the pinned input records.</summary>
    [Test]
    [Arguments("square-pin", 12d, 12d, 25d, false, false)]
    [Arguments("round-pin", 12.4, 12.2, 24d, false, true)]
    [Arguments("two-pins", 27d, 17d, 24d, false, false)]
    [Arguments("mixed-pins", 27.4, 17.2, 24d, false, true)]
    [Arguments("low-pad", 17d, 13d, 18d, true, false)]
    [Arguments("thick-pin", 14d, 14d, 23d, true, false)]
    public async Task Should_shell_the_base_and_keep_branches_that_cannot_hold_a_cavity(string scenario,
        double x, double y, double z, bool isVoid, bool nativeFallback)
    {
        var (source, native) = await ReadBranchStock(scenario);
        var expected = native[scenario];
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(expected[7]).IsEqualTo(nativeFallback ? 1d : 0d);
        var before = JsonSerializer.Serialize(source);
        var result = ReadRoundTrip(BrepOperations.Shell(source, -3));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        await CheckNativeShell(result, expected, vertexStart: 8, measureTolerance: 1e-4);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 1));
        await CheckBranchPoint(result, new(x, y, z), isVoid);
        await CheckBranchPoint(result, new(20, 15, 10), isVoid: true);
    }

    /// <summary>Closes a branch cavity when the opposing inset planes meet exactly.</summary>
    [Test]
    public async Task Should_keep_a_pin_solid_at_exactly_half_its_width()
    {
        var (source, _) = await ReadBranchStock("square-pin");
        var result = ReadRoundTrip(BrepOperations.Shell(source, -2));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(24000 + 160 - 36 * 26 * 16d).Within(1e-6);
        await CheckBranchPoint(result, new(12, 12, 25), isVoid: false);
    }

    /// <summary>Refuses a closed wall when the remaining base has no cavity clearance.</summary>
    [Test]
    public async Task Should_refuse_a_branch_shell_with_no_room_in_the_base()
    {
        var (source, native) = await ReadBranchStock("no-base-room");
        await Assert.That(native["no-base-room"][0]).IsEqualTo(0d);
        await Assert.That(native["no-base-room"][1]).IsEqualTo(1d);
        await Assert.That(() => BrepOperations.Shell(source, -11)).Throws<InvalidOperationException>();
    }

    /// <summary>Checks the joined conic cavity, exact circular roof rim, and one connected interior void.</summary>
    [Test]
    [Arguments("thick-round", 23d, 1)]
    [Arguments("shallow-round", 18d, 1)]
    [Arguments("taper-round", 23d, 1)]
    [Arguments("two-round", 23d, 2)]
    [Arguments("mixed-cavities", 23d, 1)]
    [Arguments("taper-apex", 23d, 1)]
    public async Task Should_extend_the_inward_cavity_through_a_curved_footprint(string scenario, double height,
        int circularOpenings)
    {
        var (source, expected) = await ReadCurvedBranchStock(scenario);
        await Assert.That(expected[0]).IsEqualTo(1d);
        var result = ReadRoundTrip(BrepOperations.Shell(source, -3));
        await CheckNativeShell(result, expected, measureTolerance: 1e-3);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 1));
        await CheckBranchPoint(result, new(12.25, 12.5, height), isVoid: true);
        await CheckBranchPoint(result, new(12.25, 12.5, 14), isVoid: true);
        if (scenario is "two-round" or "mixed-cavities")
            await CheckBranchPoint(result, new(31.25, 19.5, 23), isVoid: true);

        var rims = result.Edges.ToArray().Where(edge => edge.StartVertex == edge.EndVertex &&
            Math.Abs(edge.Curve.Evaluate(edge.Interval.Min).Z - 17) < 1e-8).ToArray();
        await Assert.That(rims.Length).IsEqualTo(circularOpenings);
        foreach (var edge in rims)
        {
            var vertex = edge.Curve.Evaluate(edge.Interval.Min);
            var (cx, cy) = vertex.X < 25 ? (12d, 12d) : (31d, 19d);
            var radius = double.Hypot(vertex.X - cx, vertex.Y - cy);
            foreach (var station in new[] { .11, .32, .58, .87 })
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(station));
                await Assert.That(point.Z).IsEqualTo(17d).Within(1e-9);
                await Assert.That(double.Hypot(point.X - cx, point.Y - cy)).IsEqualTo(radius).Within(1e-9);
            }
        }
    }

    /// <summary>Checks the closed voids left above pinched rims and the unchanged source boundary.</summary>
    [Test]
    [Arguments("widen-solo", 1, 12d)]
    [Arguments("widen-steep", 1, 12d)]
    [Arguments("widen-with-pin", 1, 12d)]
    [Arguments("widen-with-boss", 1, 12d)]
    [Arguments("two-widen", 2, 12d)]
    [Arguments("widen-overhang", 1, 2.75d)]
    public async Task Should_keep_the_natively_detached_conic_voids(string scenario, int cavities, double x)
    {
        var (source, native) = await ReadPinchedStock(scenario);
        await Assert.That(native[0]).IsEqualTo(1d);
        var before = JsonSerializer.Serialize(source);
        var result = ReadRoundTrip(BrepOperations.Shell(source, -3));
        await CheckNativeShell(result, native, measureTolerance: 1e-3);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, cavities));
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        await CheckBranchPoint(result, new(x + .125, 12.25, 26), isVoid: true);
        await CheckBranchPoint(result, new(x + .125, 12.25, 21), isVoid: false);
        await CheckBranchPoint(result, new(20, 15, 10), isVoid: false);
        if (scenario is "two-widen" or "widen-with-boss" or "widen-with-pin")
            await CheckBranchPoint(result, new(31.25, 19.25, 24), isVoid: scenario == "two-widen");
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    /// <summary>Checks the native refusal classes for consumed or unsound widening branches.</summary>
    [Test]
    [Arguments("widen-gentle")]
    [Arguments("widen-consumed")]
    [Arguments("widen-point-throat")]
    [Arguments("widen-shallow-base")]
    public async Task Should_refuse_the_native_unsound_conic_insets(string scenario)
    {
        var (source, native) = await ReadPinchedStock(scenario);
        await Assert.That(native[0]).IsEqualTo(0d);
        var before = JsonSerializer.Serialize(source);
        await Assert.That(() => BrepOperations.Shell(source, -3)).Throws<InvalidOperationException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static async Task CheckBranchPoint(Brep body, Point3d point, bool isVoid)
    {
        var match = body.ClassifyPoint(point, includeBoundary: false);
        await Assert.That(match.Region.HasValue).IsTrue();
        var region = body.GetRegion(match.Region!.Value);
        await Assert.That(region.IsExterior).IsFalse();
        await Assert.That(region.IsVoid).IsEqualTo(isVoid);
    }

    private static async Task<(BrepRecord Stock, IReadOnlyDictionary<string, double[]> Native)> ReadBranchStock(string scenario)
    {
        var (record, native) = await SolidCoreReference.ReadRecord("thin_feature_shells", "TEDTOOLKIT_THIN_FEATURE_SHELLS_REFERENCE",
            $"{scenario}-stock");
        return (SolidCoreBrepReference.Read(record), native);
    }

    private static async Task<(BrepRecord Stock, double[] Expected)> ReadCurvedBranchStock(string scenario)
    {
        var (record, native) = await SolidCoreReference.ReadRecord("curved_branch_shells", "TEDTOOLKIT_CURVED_BRANCH_SHELLS_REFERENCE",
            $"{scenario}-stock");
        return (SolidCoreBrepReference.Read(record), native[scenario]);
    }

    private static async Task<(BrepRecord Stock, double[] Expected)> ReadPinchedStock(string scenario)
    {
        var (record, native) = await SolidCoreReference.ReadRecord("pinched_curved_shells", "TEDTOOLKIT_PINCHED_CURVED_SHELLS_REFERENCE",
            $"{scenario}-stock");
        return (SolidCoreBrepReference.Read(record), native[scenario]);
    }
}
