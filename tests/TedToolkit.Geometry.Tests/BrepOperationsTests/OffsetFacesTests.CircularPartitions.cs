using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    /// <summary>Checks the native stock partitions, solid measures, and exact joined circular rims.</summary>
    [Test]
    [Arguments("disk-up", 2d, 1, 2)]
    [Arguments("disk-down", -2d, 1, 2)]
    [Arguments("two-disks-up", 1.5d, 2, 4)]
    [Arguments("two-disks-down", -1.5d, 2, 4)]
    [Arguments("surround-up", 2d, 1, 2)]
    [Arguments("surround-down", -2d, 1, 2)]
    [Arguments("all-up", 2d, 2, 0)]
    public async Task Should_close_the_native_circular_steps(string scenario, double distance, int selectedCount, int rimCount)
    {
        var (stock, native) = await ReadCircularStep(scenario);
        var selection = SelectProfileStep(stock, scenario.StartsWith("surround", StringComparison.Ordinal), scenario == "all-up");
        await Assert.That(selection.Length).IsEqualTo(selectedCount);
        await Assert.That(native[scenario][0]).IsEqualTo(1d);
        var moved = await Compare(stock, selection, distance, native[scenario], native[$"history-{scenario}"]);
        var rims = Enumerable.Range(0, moved.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = moved.GetEdge(id);
            return edge.StartVertex == edge.EndVertex;
        }).ToArray();
        await Assert.That(rims.Length).IsEqualTo(rimCount);
        foreach (var id in rims)
        {
            var edge = moved.GetEdge(id);
            var first = edge.Curve.Evaluate(edge.Interval.Min);
            var (x, y, r) = first.X < 24 ? (12d, 12d, 5d) : (31d, 19d, 4d);
            await Assert.That(Math.Min(Math.Abs(first.Z - 20), Math.Abs(first.Z - 20 - distance))).IsLessThan(1e-9);
            var uses = moved.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var t in new[] { .12, .37, .62, .87 })
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(t));
                await Assert.That(point.Z).IsEqualTo(first.Z).Within(1e-9);
                await Assert.That(double.Hypot(point.X - x, point.Y - y)).IsEqualTo(r).Within(1e-9);
            }
        }
    }

    /// <summary>Checks that the circular recess cannot traverse the floor.</summary>
    [Test]
    public async Task Should_refuse_the_native_overdeep_circular_step()
    {
        const string scenario = "disk-through-floor";
        var (stock, observations) = await ReadCircularStep(scenario);
        var native = observations[scenario];
        var selection = SelectProfileStep(stock);
        await Assert.That(selection.Length).IsEqualTo(1);
        await Assert.That(native[0]).IsEqualTo(0d);
        await Assert.That(native[1]).IsEqualTo(1d);
        await Assert.That(() => stock.OffsetFaces(selection, -25)).Throws<InvalidOperationException>();
    }

    private static async Task<(Brep Stock, IReadOnlyDictionary<string, double[]> Observations)> ReadCircularStep(string scenario)
    {
        var (record, native) = await SolidCoreReference.ReadRecord("circular_face_steps",
            "TEDTOOLKIT_CIRCULAR_FACE_STEPS_REFERENCE", $"{scenario}-stock");
        return (BrepConverter.ToKernel(SolidCoreBrepReference.Read(record)), native);
    }

    private static BrepFaceId[] SelectProfileStep(Brep stock, bool selectSurrounding = false, bool entireRoof = false) =>
        Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
        {
            var bounds = stock.GetFaceBounds(id, modelTolerance: 0);
            if (Math.Abs(bounds.Min.Z - 20) > 1e-8 || Math.Abs(bounds.Max.Z - 20) > 1e-8)
                return false;
            var interior = bounds.Size.X < 20;
            return entireRoof || interior != selectSurrounding;
        }).ToArray();
}
