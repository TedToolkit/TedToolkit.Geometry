using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepPrimitivesTests;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed partial class PiecewiseMergeTests
{
    [Test]
    [Arguments("only-wire", false)]
    [Arguments("only-wire", true)]
    [Arguments("only-point", false)]
    [Arguments("only-point", true)]
    [Arguments("cross-box", false)]
    [Arguments("cross-box", true)]
    [Arguments("wire-in-box", false)]
    [Arguments("wire-in-box", true)]
    [Arguments("wire-on-face", false)]
    [Arguments("wire-on-face", true)]
    [Arguments("point-in-box", false)]
    [Arguments("point-in-box", true)]
    [Arguments("point-on-face", false)]
    [Arguments("point-on-face", true)]
    [Arguments("left-cross", false)]
    [Arguments("left-cross", true)]
    [Arguments("left-inside", false)]
    [Arguments("left-inside", true)]
    [Arguments("left-point", false)]
    [Arguments("left-point", true)]
    [Arguments("wire-wire", false)]
    [Arguments("wire-wire", true)]
    [Arguments("wire-overlap", false)]
    [Arguments("wire-overlap", true)]
    [Arguments("cross-sphere", false)]
    [Arguments("cross-sphere", true)]
    [Arguments("pure-pair", false)]
    [Arguments("pure-pair", true)]
    [Arguments("point-pair", false)]
    [Arguments("point-pair", true)]
    [Arguments("left-same-line", false)]
    [Arguments("left-same-line", true)]
    public async Task Should_match_solidcore_wire_and_shell_point_ownership(string name, bool asSheets)
    {
        var (first, second) = WireOperands(name);
        await CompareNativeWires(name, asSheets, first, second, curved: name == "cross-sphere");
    }

    [Test]
    [Arguments("circle-cross-line", false)]
    [Arguments("circle-cross-line", true)]
    [Arguments("circle-tangent", false)]
    [Arguments("circle-tangent", true)]
    [Arguments("circle-skew", false)]
    [Arguments("circle-skew", true)]
    [Arguments("two-circles", false)]
    [Arguments("two-circles", true)]
    [Arguments("same-circles", false)]
    [Arguments("same-circles", true)]
    [Arguments("circle-arc", false)]
    [Arguments("circle-arc", true)]
    [Arguments("arc-arc", false)]
    [Arguments("arc-arc", true)]
    [Arguments("ellipse-line", false)]
    [Arguments("ellipse-line", true)]
    [Arguments("circle-closed-transfer", false)]
    [Arguments("circle-closed-transfer", true)]
    public async Task Should_imprint_angular_conic_wires_in_their_original_intervals(string name, bool asSheets)
    {
        var (first, second) = ConicWireOperands(name);
        await CompareNativeWires(name, asSheets, first, second, curved: true);
    }

    private static async Task CompareNativeWires(string name, bool asSheets, Brep first, Brep second, bool curved)
    {
        var a = BrepConverter.ToRecordWithRadialUses(first);
        var b = BrepConverter.ToRecordWithRadialUses(second);
        var (result, imprinted) = BrepOperations.MergePiecewise(a, b, asSheets);
        await CompareWireRecords(name, asSheets, result, imprinted, curved);
    }

    private static async Task CompareWireRecords(string name, bool asSheets, BrepRecord result, BrepRecord imprinted, bool curved)
    {
        var observations = await SolidCoreReference.ReadObservations("piecewise_merge", "TEDTOOLKIT_PIECEWISE_MERGE_SOLIDCORE_REFERENCE");
        var mode = asSheets ? "sheets" : "material";
        await Check(result, "result");
        await Check(imprinted, "imprinted");

        async Task Check(BrepRecord record, string kind)
        {
            var key = $"{name}-{mode}-{kind}";
            var topology = observations[key];
            var body = BrepConverter.ToKernel(record, validateTopology: topology[7] == 1);
            var lower = observations[$"{key}-lower"];
            await CompareLowerTopology(body, lower);
            await Compare(record, topology, curved);
        }
    }

    private static (Brep First, Brep Second) ConicWireOperands(string name)
    {
        var circle = new Circle3d(Frame3d.Identity, 2);
        ICurve3d left = name switch
        {
            "ellipse-line" => new Ellipse3d(Frame3d.Identity, 2, 1),
            "arc-arc" => new CircularArc3d(circle, double.DegreesToRadians(15), double.DegreesToRadians(135)),
            "circle-closed-transfer" => new LineSegment3d(new(4, 4, 0), new(5, 4, 0)),
            _ => circle,
        };
        ICurve3d right = name switch
        {
            "circle-cross-line" or "ellipse-line" => new LineSegment3d(new(-3, .5, 0), new(3, .5, 0)),
            "circle-tangent" => new LineSegment3d(new(-3, 2, 0), new(3, 2, 0)),
            "circle-skew" => new LineSegment3d(new(0, 2, -1), new(0, 2, 1)),
            "two-circles" => new Circle3d(Frame3d.Identity.Translate(new(2, 0, 0)), 2),
            "circle-arc" => new CircularArc3d(circle, double.DegreesToRadians(20), double.DegreesToRadians(125)),
            "arc-arc" => new CircularArc3d(circle, double.DegreesToRadians(80), double.DegreesToRadians(175)),
            _ => circle,
        };
        var first = CreateWire(left);
        var second = CreateWire(right);
        if (name is "circle-closed-transfer" or "circle-arc" or "arc-arc" or "same-circles")
            second = BrepStitcher.Compose([Sheet(new(0, 0, 4), new(2, 0, 0), new(0, 2, 0)), second]);
        return (first, second);
    }

    private static Brep CreateWire(ICurve3d curve)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var start = new BrepVertex(curve.Evaluate(range.Min));
        var closed = curve is Circle3d or Ellipse3d;
        BrepVertex[] vertices = closed ? [start] : [start, new(curve.Evaluate(range.Max, SplineKnotSide.Left))];
        return new(vertices, [new(curve, range, new(0), new(closed ? 0 : 1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
    }

    private static async Task CompareLowerTopology(Brep body, double[] native)
    {
        var entries = new List<(int Kind, int Owner, Point3d A, Point3d B)>();
        foreach (var shell in body.Shells.ToArray())
        {
            var region = body.GetRegion(shell.Region);
            var owner = region.IsExterior ? 0 : region.IsVoid ? 2 : 1;
            foreach (var id in shell.WireEdges)
            {
                var edge = body.GetEdge(id);
                entries.Add((1, owner, body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point));
            }
            if (shell.Vertex is { } vertex)
            {
                var point = body.GetVertex(vertex).Point;
                entries.Add((0, owner, point, point));
            }
        }
        await Assert.That(entries.Count).IsEqualTo((int)native[0]);
        for (var i = 1; i < native.Length; i += 8)
        {
            var kind = (int)native[i];
            var owner = (int)native[i + 1];
            var a = new Point3d(native[i + 2], native[i + 3], native[i + 4]);
            var b = new Point3d(native[i + 5], native[i + 6], native[i + 7]);
            var match = entries.FindIndex(entry => entry.Kind == kind && entry.Owner == owner &&
                (Near(a, entry.A) && Near(b, entry.B) || Near(a, entry.B) && Near(b, entry.A)));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"entity {kind} with endpoints {a}, {b} in region kind {owner}");
            entries.RemoveAt(match);
        }

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-7;
    }

    private static (Brep First, Brep Second) WireOperands(string name)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, 4);
        var empty = new Brep([], [], [], [], [], [new(true, [])]);
        var first = name switch
        {
            "left-cross" or "left-inside" or "left-point" or "pure-pair" or "point-pair" => empty,
            "cross-sphere" => BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5),
            _ => box,
        };
        var second = name switch
        {
            "only-wire" or "only-point" or "pure-pair" or "point-pair" => empty,
            "left-cross" or "left-inside" or "left-point" => box,
            _ => Sheet(new(0, 0, 8), new(2, 0, 0), new(0, 2, 0)),
        };
        return name switch
        {
            "only-wire" or "cross-box" => (first, Wire(second, new(-1, 2, 2), new(5, 2, 2))),
            "wire-in-box" => (first, Wire(second, new(1, 2, 2), new(3, 2, 2))),
            "wire-on-face" => (first, Wire(second, new(1, 1, 0), new(3, 1, 0))),
            "only-point" or "point-on-face" => (first, Point(second, new(2, 2, 0))),
            "point-in-box" => (first, Point(second, new(2, 2, 2))),
            "left-cross" => (Wire(first, new(-1, 2, 2), new(5, 2, 2)), second),
            "left-inside" => (Wire(first, new(1, 2, 2), new(3, 2, 2)), second),
            "left-point" => (Point(first, new(2, 2, 2)), second),
            "wire-wire" or "pure-pair" => (Wire(first, new(0, 0, 6), new(4, 0, 6)), Wire(second, new(2, -1, 6), new(2, 1, 6))),
            "wire-overlap" or "left-same-line" => (Wire(first, new(0, 0, 6), new(4, 0, 6)),
                Wire(second, new(2, 0, 6), new(name == "wire-overlap" ? 6 : 4, 0, 6))),
            "cross-sphere" => (first, Wire(second, new(-2, .5, 0), new(2, .5, 0))),
            "point-pair" => (Point(first, default), Point(second, default)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };

        static Brep Wire(Brep body, Point3d start, Point3d end) => BrepTestTopology.AddExteriorComponent(body, [start, end]);

        static Brep Point(Brep body, Point3d point)
        {
            var regions = body.Regions.ToArray();
            var exterior = Array.FindIndex(regions, region => region.IsExterior);
            regions[exterior] = new(true, [.. regions[exterior].Shells, new(body.Shells.Length)]);
            return new([.. body.Vertices, new(point)], body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
                [.. body.Shells, new(new(exterior), [], [], new(body.Vertices.Length))], regions, tolerance: body.Tolerance);
        }
    }
}
