using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CreatePlanarPathSweepTests
{
    /// <summary>Verifies that a rectangular line–arc–line sweep closes at the generated circular rails.</summary>
    [Test]
    public async Task Should_cover_roundoff_at_the_shared_end_of_a_circular_span()
    {
        // The inner sweep of the #566 gallery bar has a 7 × 4 section and stops half a millimeter short.
        var haveBend = Frame3d.TryCreate(new(30, 0, -30), new(-1, 0, 0), new(0, 0, -1), out var bend);
        await Assert.That(haveBend).IsTrue();
        Point3d a = new(0, -2, -3.5), b = new(0, 2, -3.5), c = new(0, 2, 3.5), d = new(0, -2, 3.5);
        ICurve3d[] section = [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)];
        ICurve3d[] path =
        [
            new LineSegment3d(new(0, 0, 0), new(0, 0, -30)),
            new CircularArc3d(new(bend, 30), 0, Math.PI / 2),
            new LineSegment3d(new(30, 0, -60), new(59.5, 0, -60)),
        ];

        var body = BrepPrimitives.CreatePlanarPathSweep(section, path);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((14, 28, 16));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(28 * (59.5 + 15 * Math.PI)).Within(1e-6);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var edgeIds = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var arcs = edgeIds.Where(id => body.GetEdge(id).Curve is BSplineCurve { Degree: 2, Weights.IsEmpty: false }).ToArray();
        await Assert.That(arcs.Length).IsEqualTo(4);
        await Assert.That(arcs.Any(id => body.GetEdge(id).Tolerance > 0)).IsTrue();
        await Assert.That(edgeIds.Except(arcs).All(id => body.GetEdge(id).Tolerance == 0)).IsTrue();
        await Assert.That(body.Edges.ToArray().Max(edge => edge.Tolerance)).IsLessThan(1e-12);
        await Assert.That(body.Vertices.ToArray().Max(vertex => vertex.Tolerance)).IsLessThan(1e-12);
        await Assert.That(body.Tolerance).IsEqualTo(Brep.DefaultTolerance);
        foreach (var id in arcs)
        {
            var edge = body.GetEdge(id);
            var first = edge.Curve.Evaluate(edge.Interval.Min);
            var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var radius = Math.Abs(first.X - 30);
            await Assert.That(double.Hypot(middle.X - 30, middle.Z + 30)).IsEqualTo(radius).Within(1e-12);
            await Assert.That(middle.Y).IsEqualTo(first.Y).Within(1e-12);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses[0].Face == uses[1].Face).IsFalse();
        }

        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }
}
