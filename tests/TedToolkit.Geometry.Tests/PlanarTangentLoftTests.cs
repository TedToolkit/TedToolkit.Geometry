using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarTangentLoftTests
{
    [Test]
    [Arguments(CurveEnd.Start)]
    [Arguments(CurveEnd.End)]
    public async Task Should_sew_parallel_rectangles_and_preserve_the_end_derivative_after_record_exchange(CurveEnd end)
    {
        var first = new PlanarLoftSectionRecord(new(default, new(1, 0, 0), new(0, 1, 0)), PlanarProfileConverter.ToRecord(Rectangle()));
        var last = first with { Plane = first.Plane with { Origin = new(3, 0, 30) } };
        var result = BrepOperations.LoftSheetPlanarG1(first, last, end, crown: 2);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result.Body, validateTopology: true);

        await Assert.That(body.Faces.Length).IsEqualTo(4);
        await Assert.That(body.Edges.Length).IsEqualTo(12);
        await Assert.That(body.Shells.Length).IsEqualTo(1);
        var run = new Vector3d(3, 0, 30);
        var level = end == CurveEnd.Start ? 0 : 30;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var surface = body.GetFace(new(i)).Surface;
            var chart = surface.ActiveSurfaceBounds;
            var (u, v) = (chart.U, chart.V);
            (Point2d Uv, bool RunU)[] sides =
            [
                (new(u.Min, v.Midpoint), true), (new(u.Max, v.Midpoint), true),
                (new(u.Midpoint, v.Min), false), (new(u.Midpoint, v.Max), false),
            ];
            var rim = sides.Single(side => Math.Abs(surface.Evaluate(side.Uv.X, side.Uv.Y).Z - level) < 1e-10);
            var values = surface.EvaluateWithDerivatives(rim.Uv.X, rim.Uv.Y);
            var derivative = rim.RunU ? values.DerivativeU : values.DerivativeV;
            await Assert.That(derivative.Cross(run).Length).IsLessThan(1e-9);
            await Assert.That(derivative.Length).IsEqualTo(run.Length).Within(1e-9);
            var source = result.FaceSources[i];
            await Assert.That(source.Length).IsEqualTo(2);
            await Assert.That(source[0] + 4).IsEqualTo(source[1]);
        }
    }

    [Test]
    public async Task Should_match_a_rectangular_rim_to_one_authored_circle_and_trace_each_result_face()
    {
        var first = new PlanarLoftSection(Frame3d.Identity, Rectangle());
        var circle = new PlanarProfileLoop([new ProfileArc(new(5, 4), 3, 0, Math.Tau)]);
        var last = new PlanarLoftSection(Frame3d.Identity.Translate(new(0, 0, 8)), circle);
        var result = BrepPrimitives.CreatePlanarTangentLoftSheet(first, last, CurveEnd.Start);

        await Assert.That(result.Body.Faces.Length).IsEqualTo(4);
        await Assert.That(result.Body.Edges.Length).IsEqualTo(12);
        await Assert.That(result.FaceSources.SelectMany(source => source).Distinct().Order().SequenceEqual([0, 1, 2, 3, 4])).IsTrue();
        await Assert.That(result.FaceSources.All(source => source.Contains(4))).IsTrue();
    }

    [Test]
    public async Task Should_refuse_an_in_plane_connector_or_an_unsupported_crown()
    {
        var first = new PlanarLoftSection(Frame3d.Identity, Rectangle());
        var degenerate = first with { Plane = first.Plane.Translate(new(4, 0, 0)) };
        var raised = first with { Plane = first.Plane.Translate(new(4, 0, 10)) };
        await Assert.That(() => BrepPrimitives.CreatePlanarTangentLoftSheet(first, degenerate, CurveEnd.Start)).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreatePlanarTangentLoftSheet(first, raised, CurveEnd.End, crown: 4))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static PlanarProfileLoop Rectangle() => new(
    [
        new ProfileLine(new(0, 0), new(10, 0)), new ProfileLine(new(10, 0), new(10, 8)),
        new ProfileLine(new(10, 8), new(0, 8)), new ProfileLine(new(0, 8), new(0, 0)),
    ]);
}
