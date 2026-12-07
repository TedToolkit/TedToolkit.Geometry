using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed partial class PiecewiseMergeTests
{
    [Test]
    [Arguments("parabola-cross-line", false)]
    [Arguments("parabola-cross-line", true)]
    [Arguments("parabola-skew", false)]
    [Arguments("parabola-skew", true)]
    [Arguments("parabola-overlap", false)]
    [Arguments("parabola-overlap", true)]
    [Arguments("hyperbola-cross-line", false)]
    [Arguments("hyperbola-cross-line", true)]
    [Arguments("hyperbola-overlap", false)]
    [Arguments("hyperbola-overlap", true)]
    [Arguments("parabola-hyperbola", false)]
    [Arguments("parabola-hyperbola", true)]
    public async Task Should_imprint_open_conics_in_their_intrinsic_parameters(string name, bool asSheets)
    {
        var (first, second) = OpenConicOperands(name);
        var (result, imprinted) = Brep.MergePiecewise(first, second, asSheets);
        foreach (var body in new[] { result, imprinted })
        foreach (var edge in body.Edges.ToArray())
        {
            if (edge.Curve is not (Parabola3d or Hyperbola3d))
                continue;
            var start = body.GetVertex(edge.StartVertex!.Value).Point;
            var end = body.GetVertex(edge.EndVertex!.Value).Point;
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(start).Length).IsLessThanOrEqualTo(1e-7);
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(end).Length).IsLessThanOrEqualTo(1e-7);
        }
        await CompareWireRecords(name, asSheets, BrepConverter.ToRecordWithRadialUses(result),
            BrepConverter.ToRecordWithRadialUses(imprinted), curved: true);
    }

    private static (Brep First, Brep Second) OpenConicOperands(string name)
    {
        (ICurve3d Left, ICurve3d Right) curves = name switch
        {
            "parabola-cross-line" => (Parabola(-1.5, 1.5), new LineSegment3d(new(1, -3, 0), new(1, 3, 0))),
            "parabola-skew" => (Parabola(-1.5, 1.5), new LineSegment3d(new(.25, 1, -2), new(.25, 1, 2))),
            "parabola-overlap" => (Parabola(-1.5, .5), Parabola(-.5, 1.5)),
            "hyperbola-cross-line" => (Hyperbola(-1.5, 1.5), new LineSegment3d(new(1.3, -3, 0), new(1.3, 3, 0))),
            "hyperbola-overlap" => (Hyperbola(-1.5, .5), Hyperbola(-.5, 1.5)),
            "parabola-hyperbola" => (Parabola(-2.7, 2.7), Hyperbola(-2.6, 2.6)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var first = CreateWire(curves.Left);
        var second = CreateWire(curves.Right);
        if (name.EndsWith("-overlap", StringComparison.Ordinal))
            second = BrepStitcher.Compose([Sheet(new(0, 0, 4), new(2, 0, 0), new(0, 2, 0)), second]);
        return (first, second);

        static Parabola3d Parabola(double start, double end) => new(Frame3d.Identity, 1, new ParameterInterval(start, end));
        static Hyperbola3d Hyperbola(double start, double end) => new(Frame3d.Identity, 1, 1, new ParameterInterval(start, end));
    }
}
