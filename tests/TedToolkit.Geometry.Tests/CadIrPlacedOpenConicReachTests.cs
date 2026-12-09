using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPlacedOpenConicReachTests
{
    private const double Tolerance = 1e-6;
    private const double Stretch = 1 + 1e-14;
    private const string Prefix = "reach:open-conic";

    /// <summary>Certifies authored open conics by their placed vertex or center and bounded NURBS by their controls.</summary>
    [Test]
    [Arguments(false, 500_000d, false, true)]
    [Arguments(false, 1_200_000d, false, false)]
    [Arguments(false, 4_000_000d, false, false)]
    [Arguments(true, 500_000d, false, true)]
    [Arguments(true, 1_200_000d, false, false)]
    [Arguments(true, 4_000_000d, false, false)]
    [Arguments(false, 500_000d, true, true)]
    [Arguments(false, 1_200_000d, true, false)]
    [Arguments(true, 500_000d, true, true)]
    [Arguments(true, 1_200_000d, true, false)]
    public async Task Should_hold_a_placed_open_conic_to_its_native_reach(bool hyperbola, double x, bool nested, bool fits)
    {
        var log2 = Math.Log(2d);
        var interval = hyperbola ? new ParameterInterval(-log2, log2) : new(-.5, .75);
        var points = new[] { First(x), Last(x), new Point3d(x - 1, 0, 0) };
        var area = hyperbola ? 6 * log2 + 2.25 : 205d / 192;

        var document = CreateDocument(points, x, interval);
        var row = document["model"]!["curves"]![0]!;
        row["geometry"] = OpenConic(hyperbola, x);
        await CheckSheet(CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document)), hyperbola, x, interval, area, points);

        var basisX = nested ? 0 : x;
        row["geometry"] = Place(OpenConic(hyperbola, basisX), x, nested);
        var placed = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(placed);
        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(placed);
        if (fits)
        {
            await CheckSheet(strict, hyperbola, x, interval, area, points);
            await CheckSheet(recovery, hyperbola, x, interval, area, points);
        }
        else
        {
            await CheckRefusal(strict);
            // The only face needs the refused conic. No sheet remains for recovery.
            await CheckRefusal(recovery);
        }

        if (x != 1_200_000)
            return;
        // The positive control supplies the actual bounded NURBS. Its vertex or center
        // is absent as a carrier datum, even though the physical edge is the same conic.
        var middle = hyperbola ? new Point3d(basisX + 1.6, 0, 0) : new Point3d(basisX - .375, .25, 0);
        var knots = new JsonArray(interval.Min, interval.Min, interval.Min, interval.Max, interval.Max, interval.Max);
        row["geometry"] = Place(Spline([First(basisX), middle, Last(basisX)], knots, hyperbola ? new[] { 1d, 1.25, 1 } : null),
            x, nested);
        var bounded = JsonSerializer.SerializeToUtf8Bytes(document);
        await CheckSheet(CadIrGeometryReader.ReadBodies(bounded), hyperbola, x, interval, area, points);
        await CheckSheet(CadIrGeometryReader.ReadBodiesRecoveringFaces(bounded), hyperbola, x, interval, area, points);

        Point3d First(double center) => hyperbola ? new(center + 2.5, -2.25, 0) : new(center + .25, -1, 0);
        Point3d Last(double center) => hyperbola ? new(center + 2.5, 2.25, 0) : new(center + .5625, 1.5, 0);
    }

    private static async Task CheckSheet(CadIrGeometryImport result, bool hyperbola, double x, ParameterInterval interval,
        double area, Point3d[] points)
    {
        await Assert.That(result.Failures.IsEmpty).IsTrue();
        var region = result.Regions.Single();
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(region.Record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 3, 3));
        await Assert.That(body.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet().SetEquals(points)).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(.5 * Tolerance);
        var plane = body.GetFace(new(0)).Plane ?? throw new InvalidOperationException("The sheet must retain its planar support.");
        await Assert.That(plane is { Origin.Z: 0, AxisU.Z: 0, AxisV.Z: 0 }).IsTrue();
        var selected = Enumerable.Range(0, body.Edges.Length).Single(i => body.GetEdge(new(i)).Curve is BSplineCurve { Degree: 2 });
        var edge = body.GetEdge(new(selected));
        await Assert.That(edge.Interval).IsEqualTo(interval);
        await Assert.That(((BSplineCurve)edge.Curve).Weights.Length).IsEqualTo(hyperbola ? 3 : 0);
        var trim = ReadTrim(body, new(selected));
        var guide = trim.ParameterCurve ?? throw new InvalidOperationException("The conic edge must retain its UV lift.");
        await Assert.That(guide.DomainStart <= interval.Min && interval.Max <= guide.DomainEnd).IsTrue();
        var residual = 0d;
        var lift = 0d;
        var previousY = double.NegativeInfinity;
        var increasing = true;
        for (var station = 0; station <= 32; station++)
        {
            var t = interval.Evaluate(station / 32d);
            var side = station == 32 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var point = edge.Curve.Evaluate(t, side);
            var localX = point.X - x;
            // Interior hyperbola knots use the rational clock. Its implicit equation and branch
            // establish the geometry claim without identifying that clock with hyperbolic radians.
            residual = Math.Max(residual, hyperbola ? Math.Abs(localX * localX / 4 - point.Y * point.Y / 9 - 1) :
                Math.Max(Math.Abs(localX - t * t), Math.Abs(point.Y - 2 * t)));
            increasing &= point.Y > previousY && (!hyperbola || localX >= 2 - 1e-8);
            previousY = point.Y;
            var uv = guide.Evaluate(t, side);
            var lifted = plane.Evaluate(uv.X, uv.Y);
            lift = Math.Max(lift, new Vector3d(lifted.X - point.X, lifted.Y - point.Y, lifted.Z - point.Z).Length);
        }
        await Assert.That(increasing).IsTrue();
        await Assert.That(residual).IsLessThanOrEqualTo(1e-8);
        await Assert.That(lift).IsLessThanOrEqualTo(Tolerance);
    }

    private static BrepTrim ReadTrim(Brep body, BrepEdgeId edge)
    {
        var uses = body.GetRadialEdgeUses(edge);
        if (uses.Length != 1)
            throw new InvalidOperationException("The conic must have one authored radial occurrence.");
        var use = uses[0];
        return body.GetLoopTrim(new(use.Face, false), body.GetFace(use.Face).Loops[use.LoopIndex], use.TrimIndex);
    }

    private static async Task CheckRefusal(CadIrGeometryImport result)
    {
        await Assert.That(result.Regions.IsEmpty).IsTrue();
        var failure = result.Failures.Single();
        await Assert.That((failure.BodyId, failure.RegionId)).IsEqualTo((Id("body"), Id("region")));
        await Assert.That(failure.Message).Contains("placement roundoff");
    }

    private static JsonObject OpenConic(bool hyperbola, double x)
    {
        var geometry = new JsonObject
        {
            ["kind"] = hyperbola ? "hyperbola" : "parabola",
            ["axis"] = Point(new(0, 0, 1)), ["major_direction"] = Point(new(1, 0, 0)),
        };
        if (hyperbola)
        {
            geometry["center"] = Point(new(x, 0, 0));
            geometry["major_radius"] = 2;
            geometry["minor_radius"] = 3;
        }
        else
        {
            geometry["vertex"] = Point(new(x, 0, 0));
            geometry["focal_distance"] = 1;
        }
        return geometry;
    }

    private static JsonObject Place(JsonObject basis, double x, bool nested)
    {
        // The pinned near map fixes z=0 pointwise. The nested maps also compose to
        // identity on its local lengths while placing the original center at x.
        return nested ? Transform(Transform(basis, 2, 2, x / 2), .5, .5 * Stretch, .75 * x) :
            Transform(basis, 1, Stretch, 0);

        static JsonObject Transform(JsonObject content, double scale, double zScale, double translation) => new()
        {
            ["kind"] = "transformed", ["basis"] = content,
            ["transform"] = new JsonArray(new JsonArray(scale, 0, 0, translation), new JsonArray(0, scale, 0, 0),
                new JsonArray(0, 0, zScale, 0)),
        };
    }

    private static JsonObject CreateDocument(Point3d[] points, double x, ParameterInterval conic)
    {
        var model = new JsonObject();
        foreach (var table in new[] { "bodies", "regions", "shells", "faces", "loops", "coedges", "edges", "vertices", "points", "surfaces", "curves", "subds" })
            model.Add(table, new JsonArray());
        Put("bodies", "body", new() { ["kind"] = "sheet", ["regions"] = new JsonArray(Id("region")) });
        Put("regions", "region", new() { ["body"] = Id("body"), ["shells"] = new JsonArray(Id("shell")) });
        Put("shells", "shell", new() { ["region"] = Id("region"), ["members"] = new JsonArray(
            new JsonObject { ["kind"] = "face", ["id"] = Id("face") }) });
        Put("faces", "face", new()
        {
            ["shell"] = Id("shell"), ["surface"] = Id("surface"), ["sense"] = "forward",
            ["loops"] = new JsonObject { ["classification"] = "classified", ["outer"] = Id("loop"), ["inner"] = new JsonArray() },
        });
        Put("surfaces", "surface", new() { ["geometry"] = new JsonObject
        {
            ["kind"] = "plane", ["origin"] = Point(new(x, 0, 0)), ["u_axis"] = Point(new(1, 0, 0)),
            ["normal"] = Point(new(0, 0, 1)),
        } });
        var coedges = new JsonArray();
        Put("loops", "loop", new() { ["face"] = Id("face"), ["boundary"] = new JsonObject { ["kind"] = "ring", ["coedges"] = coedges } });
        for (var i = 0; i < points.Length; i++)
        {
            var next = (i + 1) % points.Length;
            Put("points", $"p{i}", new() { ["position"] = Point(points[i]) });
            Put("vertices", $"v{i}", new() { ["point"] = Id($"p{i}") });
            coedges.Add(Id($"use{i}"));
            Put("coedges", $"use{i}", new()
            {
                ["owner_loop"] = Id("loop"), ["edge"] = Id($"edge{i}"), ["sense"] = "forward", ["radial_next"] = Id($"use{i}"),
            });
            var span = i == 0 ? conic : new ParameterInterval(0, 1);
            Put("edges", $"edge{i}", new()
            {
                ["start"] = Id($"v{i}"), ["end"] = Id($"v{next}"),
                ["carrier"] = new JsonObject { ["curve"] = Id($"curve{i}"), ["param_range"] = new JsonArray(span.Min, span.Max) },
            });
            Put("curves", $"curve{i}", new() { ["geometry"] = Spline([points[i], points[next]],
                new JsonArray(span.Min, span.Min, span.Max, span.Max), null) });
        }
        return new()
        {
            ["ir_version"] = "10", ["decode_depth"] = "geometry",
            ["units"] = new JsonObject { ["length"] = "millimeter" },
            ["tolerances"] = new JsonObject { ["linear"] = Tolerance, ["angular"] = 1e-10 },
            ["model"] = model, ["native"] = new JsonObject(),
        };

        void Put(string table, string name, JsonObject row)
        {
            row["id"] = Id(name);
            model[table]!.AsArray().Add(row);
        }
    }

    private static JsonObject Spline(Point3d[] controls, JsonArray knots, double[]? weights)
    {
        var points = new JsonArray();
        for (var i = 0; i < controls.Length; i++)
            points.Add(weights is null ? Point(controls[i]) : new JsonObject { ["point"] = Point(controls[i]), ["weight"] = weights[i] });
        return new()
        {
            ["kind"] = "nurbs", ["degree"] = controls.Length - 1, ["knots"] = knots, ["periodic"] = false,
            ["poles"] = new JsonObject { ["form"] = weights is null ? "polynomial" : "rational", ["points"] = points },
        };
    }

    private static string Id(string name) => Prefix + ":" + name;
    private static JsonObject Point(Point3d point) => new() { ["x"] = point.X, ["y"] = point.Y, ["z"] = point.Z };
}
