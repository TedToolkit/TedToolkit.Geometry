using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPlacedLineDirectionTests
{
    private const string Prefix = "reach:placed-line";
    private const double Tilt = 1d / 2_147_483_648;
    private const double Length = 1 << 20;
    private const double CrossSize = 4096;
    private const double Far = 1 << 23;
    private const double Tolerance = 1e-6;

    /// <summary>Applies the native direction encoding bound to placed lines and preserves the admitted edge clock and geometry.</summary>
    [Test]
    [Arguments(1d, false, 1d, false, true)]
    [Arguments(Far, false, 1d, false, false)]
    [Arguments(Far, true, 1d, false, true)]
    [Arguments(1d, false, 2d, true, true)]
    [Arguments(Far, false, 1d, true, false)]
    public async Task Should_hold_placed_bare_lines_to_the_represented_direction(double y, bool polynomial,
        double scale, bool inferClock, bool fits)
    {
        var origin = new Point3d(0, y, 0);
        var finish = new Point3d(Length, y + Length * Tilt, 0);
        if (!Frame3d.TryCreate(origin, new(1, Tilt, 0), new(-Tilt, 1, 0), out var frame))
            throw new InvalidOperationException("The pinned rotation must produce a proper box frame.");
        var box = BrepPrimitives.CreateBox(frame, Length, CrossSize, CrossSize);
        var source = BrepConverter.ToRecordWithRadialUses(box) with { Tolerance = Tolerance };
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(source, Prefix))!;
        var model = document["model"]!;
        var edges = model["edges"]!.AsArray().OfType<JsonObject>().ToArray();
        var edge = edges.Single(candidate => Matches(Held(Text(candidate, "start")), Held(Text(candidate, "end")), origin, finish));
        foreach (var other in edges.Where(candidate => !ReferenceEquals(candidate, edge)))
        {
            var link = other["carrier"]!;
            var range = link["param_range"]!;
            Find(model, "curves", Text(link, "curve"))["geometry"] = Spline(range[0]!.GetValue<double>(), range[1]!.GetValue<double>(),
                Held(Text(other, "start")), Held(Text(other, "end")));
        }

        var carrier = edge["carrier"]!.AsObject();
        var row = Find(model, "curves", Text(carrier, "curve"));
        var sign = Held(Text(edge, "start")) == origin ? 1 : -1;
        var first = sign > 0 ? 0 : -Length / scale;
        var last = sign > 0 ? Length / scale : 0;
        var interval = new ParameterInterval(first, last);
        var start = sign > 0 ? origin : finish;
        var end = sign > 0 ? finish : origin;
        carrier["param_range"] = new JsonArray(first, last);
        var owners = RemovePreviousParameterCurves(model, Text(edge, "id"));
        await Assert.That(owners.Count).IsEqualTo(2);

        row["geometry"] = Spline(first, last, start, end);
        var input = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        var baseline = input.Regions.Single();
        await Assert.That(input.Failures.IsEmpty).IsTrue();
        await CheckFull(baseline, box, start, end, interval);
        var direction = (y + sign * scale * Tilt) - y;
        var lost = Math.Abs(direction - sign * scale * Tilt) * Math.Max(Math.Abs(first), Math.Abs(last));
        await Assert.That(lost).IsEqualTo(y == Far ? Math.ScaleB(1d, -11) : 0d);

        // SolidCore stores a line's origin and one direction step. Each placement transforms
        // that represented step, while an explicitly bounded spline transforms its controls.
        var basis = polynomial
            ? Spline(first, last, new(sign * first, 0, 0), new(sign * last, 0, 0))
            : new JsonObject { ["kind"] = "line", ["origin"] = Point(default), ["direction"] = Point(new(sign, 0, 0)) };
        if (scale != 1)
            basis = Place(basis, new JsonArray(new JsonArray(scale, 0, 0, 0), new JsonArray(0, scale, 0, 0),
                new JsonArray(0, 0, scale, 0)));
        row["geometry"] = Place(basis, new JsonArray(new JsonArray(1, -Tilt, 0, 0), new JsonArray(Tilt, 1, 0, y),
            new JsonArray(0, 0, 1, 0)));
        if (inferClock)
            carrier.Remove("param_range");
        var bytes = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(bytes);
        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
        if (fits)
        {
            await Assert.That(strict.Failures.IsEmpty).IsTrue();
            await Assert.That(recovery.Failures.IsEmpty).IsTrue();
            await CheckFull(strict.Regions.Single(), box, start, end, interval, baseline);
            await CheckFull(recovery.Regions.Single(), box, start, end, interval, baseline);
            return;
        }

        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        var failure = strict.Failures.Single();
        await Assert.That((failure.BodyId, failure.RegionId)).IsEqualTo((Prefix + ":body#0", Prefix + ":region#0"));
        await Assert.That(failure.Message).Contains("placement roundoff");
        await Assert.That(recovery.Failures.IsEmpty).IsTrue();
        var open = recovery.Regions.Single();
        await Assert.That(open.OmittedFaces.Length).IsEqualTo(2);
        await Assert.That(owners.SetEquals(open.OmittedFaces.Select(item => item.FaceId))).IsTrue();
        foreach (var omission in open.OmittedFaces)
            await Assert.That(omission.Message).Contains("placement roundoff");
        open.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(open.Record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 11, 8));
        await Assert.That(body.IsManifoldSolid).IsFalse();
        await Assert.That(SameVertices(box, body)).IsTrue();
        await Assert.That(SamePlanes(baseline, open, body)).IsTrue();

        Point3d Held(string vertex) => ReadPoint(Find(model, "points", Text(Find(model, "vertices", vertex), "point"))["position"]!);
    }

    /// <summary>Projects an inferred clock onto the represented line while retaining a supplied intrinsic range.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_infer_the_clock_from_the_represented_world_step(bool infer)
    {
        const double moved = 1024;
        const double length = 4096;
        var scale = 1 + Math.ScaleB(1d, -44);
        var worldLength = length * scale;
        var origin = new Point3d(moved, 0, 0);
        var finish = new Point3d(moved + worldLength, 0, 0);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(moved, 0, 0)), worldLength, CrossSize, CrossSize);
        var source = BrepConverter.ToRecordWithRadialUses(box) with { Tolerance = Tolerance };
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(source, Prefix))!;
        var model = document["model"]!;
        var edge = model["edges"]!.AsArray().OfType<JsonObject>().Single(candidate =>
            Matches(Held(Text(candidate, "start")), Held(Text(candidate, "end")), origin, finish));
        var carrier = edge["carrier"]!.AsObject();
        var row = Find(model, "curves", Text(carrier, "curve"));
        var sign = Held(Text(edge, "start")) == origin ? 1 : -1;
        var first = sign > 0 ? 0 : -length;
        var last = sign > 0 ? length : 0;
        var nominal = new ParameterInterval(first, last);
        var projected = sign > 0 ? new ParameterInterval(0, worldLength) : new ParameterInterval(-worldLength, 0);
        await Assert.That((moved + sign * scale) - moved).IsEqualTo((double)sign);
        await Assert.That(projected.Length - nominal.Length).IsEqualTo(Math.ScaleB(1d, -32));
        var start = sign > 0 ? origin : finish;
        var end = sign > 0 ? finish : origin;
        carrier["param_range"] = new JsonArray(first, last);
        await Assert.That(RemovePreviousParameterCurves(model, Text(edge, "id")).Count).IsEqualTo(2);

        row["geometry"] = Spline(first, last, start, end);
        var input = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        await Assert.That(input.Failures.IsEmpty).IsTrue();
        var baseline = input.Regions.Single();
        await CheckFull(baseline, box, start, end, nominal, worldLength: worldLength);

        row["geometry"] = Place(new JsonObject
        {
            ["kind"] = "line", ["origin"] = Point(default), ["direction"] = Point(new(sign, 0, 0)),
        }, new JsonArray(new JsonArray(scale, 0, 0, moved), new JsonArray(0, scale, 0, 0), new JsonArray(0, 0, scale, 0)));
        if (infer)
            carrier.Remove("param_range");

        var bytes = JsonSerializer.SerializeToUtf8Bytes(document);
        var expected = infer ? projected : nominal;
        foreach (var result in new[] { CadIrGeometryReader.ReadBodies(bytes), CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes) })
        {
            await Assert.That(result.Failures.IsEmpty).IsTrue();
            await CheckFull(result.Regions.Single(), box, start, end, expected, baseline, worldLength);
        }

        Point3d Held(string vertex) => ReadPoint(Find(model, "points", Text(Find(model, "vertices", vertex), "point"))["position"]!);
    }

    private static async Task CheckFull(CadIrImportedRegion region, Brep stock, Point3d start, Point3d end,
        ParameterInterval interval, CadIrImportedRegion? baseline = null, double worldLength = Length)
    {
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(region.Record, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(SameVertices(stock, body)).IsTrue();
        var held = body.Edges.ToArray().Single(edge => edge.StartVertex is { } a && edge.EndVertex is { } b &&
            Matches(body.GetVertex(a).Point, body.GetVertex(b).Point, start, end));
        await Assert.That(held.Interval).IsEqualTo(interval);
        var gap = 0d;
        for (var station = 0; station <= 16; station++)
        {
            var fraction = station / 16d;
            var actual = held.Curve.Evaluate(interval.Evaluate(fraction), station == 16 ? SplineKnotSide.Left : SplineKnotSide.Right);
            var expected = new Point3d(double.Lerp(start.X, end.X, fraction), double.Lerp(start.Y, end.Y, fraction), 0);
            gap = Math.Max(gap, new Vector3d(actual.X - expected.X, actual.Y - expected.Y, actual.Z).Length);
        }
        await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
        var volume = worldLength * CrossSize * CrossSize;
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(volume).Within(volume * 1e-8);
        if (baseline is not null)
            await Assert.That(SamePlanes(baseline, region, body)).IsTrue();
    }

    private static HashSet<string> RemovePreviousParameterCurves(JsonNode model, string edgeId)
    {
        var owners = new HashSet<string>(StringComparer.Ordinal);
        foreach (var use in model["coedges"]!.AsArray().OfType<JsonObject>().Where(row => Text(row, "edge") == edgeId))
        {
            owners.Add(Text(Find(model, "loops", Text(use, "owner_loop")), "face"));
            if (use["pcurves"] is not JsonArray links)
                continue;
            foreach (var link in links)
                model["pcurves"]!.AsArray().Remove(Find(model, "pcurves", Text(link!, "pcurve")));
            use.Remove("pcurves");
        }
        return owners;
    }

    private static bool SamePlanes(CadIrImportedRegion baseline, CadIrImportedRegion result, Brep actual)
    {
        var original = BrepConverter.ToKernel(baseline.Record, validateTopology: true);
        for (var i = 0; i < result.FaceOrigins.Length; i++)
        {
            var before = baseline.FaceOrigins.IndexOf(result.FaceOrigins[i]);
            if (before < 0 || original.GetFace(new(before)).Plane is not { } a || actual.GetFace(new(i)).Plane is not { } b)
                return false;
            var first = Cross(a.AxisU, a.AxisV);
            var second = Cross(b.AxisU, b.AxisV);
            var delta = new Vector3d(b.Origin.X - a.Origin.X, b.Origin.Y - a.Origin.Y, b.Origin.Z - a.Origin.Z);
            if (Math.Abs(1 - Dot(first, second)) > 1e-12 || Math.Abs(Dot(first, delta)) > Tolerance)
                return false;
        }
        return true;
    }

    private static JsonObject Place(JsonObject basis, JsonArray transform) => new()
    {
        ["kind"] = "transformed", ["basis"] = basis, ["transform"] = transform,
    };

    private static JsonObject Spline(double first, double last, Point3d start, Point3d end) => new()
    {
        ["kind"] = "nurbs", ["degree"] = 1, ["knots"] = new JsonArray(first, first, last, last), ["periodic"] = false,
        ["poles"] = new JsonObject { ["form"] = "polynomial", ["points"] = new JsonArray(Point(start), Point(end)) },
    };

    private static bool SameVertices(Brep a, Brep b) => a.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet()
        .SetEquals(b.Vertices.ToArray().Select(vertex => vertex.Point));
    private static bool Matches(Point3d a, Point3d b, Point3d start, Point3d end) =>
        (a == start && b == end) || (a == end && b == start);
    private static Vector3d Cross(Vector3d a, Vector3d b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    private static double Dot(Vector3d a, Vector3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    private static JsonObject Find(JsonNode model, string table, string id) => model[table]!.AsArray().OfType<JsonObject>()
        .Single(row => Text(row, "id") == id);
    private static string Text(JsonNode row, string key) => row[key]!.GetValue<string>();
    private static Point3d ReadPoint(JsonNode row) => new(row["x"]!.GetValue<double>(), row["y"]!.GetValue<double>(), row["z"]!.GetValue<double>());
    private static JsonObject Point(Point3d point) => new() { ["x"] = point.X, ["y"] = point.Y, ["z"] = point.Z };
}
