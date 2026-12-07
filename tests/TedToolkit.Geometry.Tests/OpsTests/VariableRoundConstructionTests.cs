using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class VariableRoundConstructionTests
{
    private static readonly double[] LinearKnots = [0, 0, 1, 1];

    /// <summary>Compares the first fixed-station refusal and a valid taper through the public Ops entry point.</summary>
    [Test]
    public async Task Should_check_room_before_trimming_a_variable_round()
    {
        Point3d[] points = [default, new(40, 0, 0), new(0, 20, 0)];
        var profile = points.Select((point, i) => (ICurve3d)new LineSegment3d(point, points[(i + 1) % points.Length])).ToArray();
        var wedge = BrepPrimitives.CreateExtrusion(profile, new(0, 0, 1), 15);
        var record = BrepConverter.ToRecord(wedge);
        var original = JsonSerializer.Serialize(record);
        var edge = EdgeAt(wedge, new(20, 0, 15));
        var guide = wedge.GetEdge(edge);
        var start = wedge.GetVertex(guide.StartVertex!.Value).Point.X == 0 ? guide.StartVertex.Value : guide.EndVertex!.Value;
        var native = await Reference();
        var error = await Assert.That(() => BrepOperations.RoundEdgeWithRadiusLaw(record, edge, start, new(1, [12, 12], LinearKnots)))
            .Throws<RoundBandException>();
        await Assert.That(error!.Refusal).IsEqualTo(RoundBandRefusal.RadiusExceedsRoom);
        await Assert.That(error.Fraction).IsEqualTo(native["law-refusal"][0]);
        await Assert.That(error.LargestProvedRadius!.Value).IsEqualTo(native["law-refusal"][1]).Within(1e-10);
        await Assert.That(wedge.GetVolume(1e-8)).IsEqualTo(native["law-refusal"][3]).Within(1e-8);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);

        var rounded = BrepOperations.RoundEdgeWithRadiusLaw(record, edge, start, new(1, [9, 0], LinearKnots));
        var result = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Compare(result, native["law-wedge"]);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    /// <summary>Checks the law's orientation at the two corners on either side of the same box edge.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_choose_the_endpoint_nearest_the_spatial_hint(bool reversed)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var original = BrepConverter.ToRecord(body);
        var edge = EdgeAt(body, new(15, 0, 10));
        var hint = new Point3d(reversed ? 30.1 : -.1, 0, 10);
        var rounded = BrepOperations.RoundEdgeWithRadiusLaw(original, edge, hint, new(1, [1.5, 3], LinearKnots));
        var closed = BrepConverter.ToKernel(rounded, validateTopology: true);
        var native = await Reference();
        await Compare(closed, native[reversed ? "law-reverse" : "law-forward"]);
        var material = closed.ClassifyPoint(new(reversed ? 29.8 : .2, .55, 9.45)).Region;
        var removed = closed.ClassifyPoint(new(reversed ? .2 : 29.8, .55, 9.45)).Region;
        await Assert.That(material.HasValue && !closed.GetRegion(material.Value).IsVoid).IsTrue();
        await Assert.That(removed.HasValue && closed.GetRegion(removed.Value).IsExterior).IsTrue();
        await Assert.That(() => BrepOperations.RoundEdgeWithRadiusLaw(original, edge, new Point3d(double.NaN, 0, 0),
            new(1, [1.5, 3], LinearKnots))).Throws<ArgumentException>();
    }

    private static async Task Compare(Brep body, double[] native)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[3]).Within(.003);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[4]).Within(.003);
    }

    private static BrepEdgeId EdgeAt(Brep body, Point3d point) => new(Enumerable.Range(0, body.Edges.Length).Single(i =>
    {
        var edge = body.GetEdge(new(i));
        return edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(point).Length < 1e-8;
    }));

    internal static Task<IReadOnlyDictionary<string, double[]>> Reference() => SolidCoreReference.ReadObservations(
        "variable_round_and_cone_offset", "TEDTOOLKIT_VARIABLE_ROUND_AND_CONE_OFFSET_REFERENCE");
}
