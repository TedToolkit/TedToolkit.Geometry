using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class VariableRoundSideCurveTests
{
    [Test]
    [Arguments("4-0")]
    [Arguments("0-4")]
    [Arguments("4-2")]
    [Arguments("2-4")]
    [Arguments("2-0")]
    [Arguments("0-2")]
    [Arguments("8-4")]
    [Arguments("4-8")]
    [Arguments("4-half")]
    [Arguments("half-4")]
    public async Task Should_cut_the_variable_round_at_its_original_side_planes(string name)
    {
        const double tolerance = 1e-6;
        var native = await SolidCoreReference.ReadObservations("variable_round_side_curve", "TEDTOOLKIT_VARIABLE_ROUND_SIDE_CURVE_REFERENCE");
        var expected = native[name];
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var id = Enumerable.Range(0, source.Edges.Length).Select(i => new BrepEdgeId(i)).Single(i =>
        {
            var edge = source.GetEdge(i);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(new(10, 10, 30)).Length < tolerance;
        });
        var selected = source.GetEdge(id);
        var forward = source.GetVertex(selected.StartVertex!.Value).Point.Y < 10;
        var radii = forward ? new[] { expected[0], expected[1] } : [expected[1], expected[0]];
        var law = new SplineRadiusLaw(1, radii, [0, 0, 1, 1]);
        await Assert.That(ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(source, id, law, out var rounded, tolerance)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(rounded!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[3]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[4]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[5]);
        await Assert.That(6000 - body.GetVolume(1e-8)).IsEqualTo(expected[2]).Within(1e-4);
        await Assert.That(body.CertifyTrimmedSurfaceLifts(tolerance, CancellationToken.None)).IsTrue();
    }
}
