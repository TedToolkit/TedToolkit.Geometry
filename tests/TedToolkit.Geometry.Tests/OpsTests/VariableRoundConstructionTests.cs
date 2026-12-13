using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class VariableRoundConstructionTests
{
    private static readonly double[] LinearKnots = [0, 0, 1, 1];

    /// <summary>Continues a constant round past the taper from either kind of start and preserves the band query.</summary>
    [Test]
    public async Task Should_continue_the_round_over_a_tapered_face()
    {
        Point3d[] points = [default, new(40, 0, 0), new(0, 20, 0)];
        var profile = points.Select((point, i) => (ICurve3d)new LineSegment3d(point, points[(i + 1) % points.Length])).ToArray();
        var wedge = BrepPrimitives.CreateExtrusion(profile, new(0, 0, 1), 15);
        var record = BrepConverter.ToRecord(wedge);
        var original = JsonSerializer.Serialize(record);
        var edge = EdgeAt(wedge, new(20, 0, 15));
        var guide = wedge.GetEdge(edge);
        var origin = new Point3d(0, 0, 15);
        var start = wedge.GetVertex(guide.StartVertex!.Value).Point == origin ? guide.StartVertex.Value : guide.EndVertex!.Value;
        var native = await Reference();
        await Assert.That(wedge.GetVolume(1e-8)).IsEqualTo(native["law-refusal"][3]).Within(1e-8);

        var constant = new SplineRadiusLaw(1, [12, 12], LinearKnots);
        var stations = Enumerable.Range(0, 33).Select(i => i / 32d).ToArray();
        var refusal = await Assert.That(() => wedge.ValidateRoundBandLaw(edge, start, stations, constant))
            .Throws<RoundBandException>();
        await Assert.That(refusal!.Refusal).IsEqualTo(RoundBandRefusal.RadiusExceedsRoom);
        await Assert.That(refusal.Edge).IsEqualTo(edge);
        await Assert.That(refusal.Fraction).IsEqualTo(13 / 32d);
        await Assert.That(refusal.LargestProvedRadius!.Value).IsEqualTo(native["law-refusal"][1]).Within(1e-10);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
        var byVertex = BrepOperations.RoundEdgeWithRadiusLaw(record, edge, start, constant);
        var byPoint = BrepOperations.RoundEdgeWithRadiusLaw(record, edge, new Point3d(40, 0, 15), constant);
        byVertex.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(byVertex)).IsEqualTo(JsonSerializer.Serialize(byPoint));
        byPoint.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(wedge, edge, constant, out var direct)).IsTrue();
        foreach (var result in new[] { BrepConverter.ToKernel(byVertex, validateTopology: true), direct! })
        {
            await Assert.That(result.IsManifoldSolid).IsTrue();
            await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((6, 12, 8));
            var removed = 16 * (1 - Math.PI / 4) * 12 * 12 + 12 * 12 * 12 / 3d;
            await Assert.That(result.GetVolume(1e-9)).IsEqualTo(6000 - removed).Within(1e-6);
            var cylinder = result.GetFace(new(5)).SurfaceLabel as CylinderFaceLabel;
            await Assert.That(cylinder?.Radius).IsEqualTo(12d);
            foreach (var point in new Point3d[] { new(0, 0, 3), new(0, 12, 15), new(16, 12, 15), new(40, 0, 3) })
                await Assert.That(result.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(point).Length)).IsLessThan(1e-10);
        }

        var taper = BrepOperations.RoundEdgeWithRadiusLaw(record, edge, start, new(1, [9, 0], LinearKnots));
        var tapered = BrepConverter.ToKernel(taper, validateTopology: true);
        await Assert.That(tapered.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Compare(tapered, native["law-wedge"]);

        var folded = new SplineRadiusLaw(3, [1, 1, 4, 4, 4, 4], [0, 0, 0, 0, .02, .04, 1, 1, 1, 1]);
        await Assert.That(() => BrepOperations.RoundEdgeWithRadiusLaw(record, edge, start, folded)).Throws<RoundBandException>();
        await Assert.That(() => BrepOperations.RoundEdgeWithRadiusLaw(record, edge, start, new(1, [15, 15], LinearKnots)))
            .Throws<RoundBandException>();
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
