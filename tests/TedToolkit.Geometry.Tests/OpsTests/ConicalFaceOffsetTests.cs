using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ConicalFaceOffsetTests
{
    private static readonly Frame3d Frame = Frame3d.Identity.Translate(new(2, -3, 4));
    private static readonly BrepFaceId WallId = new(0);

    /// <summary>Offsets the complete wall without changing the support or trim parameterization.</summary>
    [Test]
    [Arguments("cone-flaring", 3d, 6d, 1.5d, false)]
    [Arguments("cone-narrowing", 6d, 3d, -1.25d, false)]
    [Arguments("cone-swapped", 3d, 6d, 1.5d, true)]
    public async Task Should_preserve_conical_wall_parameters(string key, double atBase, double atTop, double distance, bool swapped)
    {
        var solid = BrepPrimitives.CreateCone(Frame, atBase, atTop, 8);
        if (swapped)
            solid = BrepStitcher.FlipFaces(solid, [WallId]);
        var source = BrepConverter.ToRecord(solid);
        var result = BrepOperations.OffsetSurfaces(source, [WallId], distance, .001);
        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        var shell = BrepConverter.ToKernel(restored, validateTopology: true);
        var native = (await VariableRoundConstructionTests.Reference())[key];
        await Assert.That(shell.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(shell.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.IsClosed).IsEqualTo(native[3] != 0);
        await Assert.That(shell.GetSurfaceArea(1e-8)).IsEqualTo(native[4]).Within(2e-5);

        var before = solid.GetFace(WallId).Surface;
        var offset = shell.GetFace(WallId).Surface;
        var chart = before.ActiveSurfaceBounds;
        await Assert.That(offset.ActiveSurfaceBounds).IsEqualTo(chart);
        await Assert.That(offset.KnotsU.SequenceEqual(before.KnotsU) && offset.KnotsV.SequenceEqual(before.KnotsV)).IsTrue();
        await Assert.That(offset.Weights.SequenceEqual(before.Weights)).IsTrue();
        foreach (var u in new[] { 0d, .17, .57, 1d })
            foreach (var v in new[] { 0d, .28, .74, 1d })
            {
                var (s, t) = (chart.U.Evaluate(u), chart.V.Evaluate(v));
                var (point, du, dv) = before.EvaluateWithDerivatives(s, t);
                await Assert.That(du.Cross(dv).TryUnitize(out var normal)).IsTrue();
                var expected = point.Along(normal, distance);
                await Assert.That(offset.Evaluate(s, t).OffsetFrom(expected).Length).IsLessThan(1e-10);
            }

        var loop = shell.GetLoop(shell.GetFace(WallId).Loops[0]);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var edge = shell.GetEdge(trim.Edge!.Value);
            foreach (var fraction in new[] { 0d, .23, .81, 1d })
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                var uv = trim.ParameterCurve.Evaluate(double.Lerp(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd, fraction));
                await Assert.That(point.OffsetFrom(offset.Evaluate(uv.X, uv.Y)).Length).IsLessThan(1e-10);
            }
        }
        var label = (ConeFaceLabel)shell.GetFace(WallId).SurfaceLabel!;
        await Assert.That(label.Frame.Origin.Z).IsGreaterThanOrEqualTo(native[7] - 1e-9);
        await Assert.That(label.Frame.Origin.Z).IsLessThanOrEqualTo(native[10] + 1e-9);
    }

    [Test]
    public async Task Should_refuse_an_offset_past_the_conical_axis()
    {
        var solid = BrepPrimitives.CreateCone(Frame, 3, 6, 8);
        var source = BrepConverter.ToRecord(solid);
        var native = (await VariableRoundConstructionTests.Reference())["cone-collapse"];
        await Assert.That(native[0]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.OffsetSurfaces(source, [WallId], -20, .001)).Throws<InvalidOperationException>();
    }
}
