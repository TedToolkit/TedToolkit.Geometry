using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPlacedConeReachTests
{
    private const double Radius = 5;
    private const double TopRadius = 2;
    private const double Height = 8;
    private const double Tolerance = 1e-6;
    private const double Stretch = 1 + 1e-14;
    private const string Prefix = "reach:cone";
    private static double HalfAngle => Math.Atan2(TopRadius - Radius, Height);

    /// <summary>Applies the placed cone's radial and origin reach to the strict and recovering imports of a finite frustum.</summary>
    [Test]
    [Arguments(500_000d, true)]
    [Arguments(1_200_000d, true)]
    [Arguments(2_000_000d, false)]
    public async Task Should_hold_a_solved_cone_placement_to_its_carrier_reach(double x, bool fits)
    {
        // The frustum dimensions come from solidcore-cadir/src/write/tests.rs.
        var original = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(x, 0, 0)), Radius, TopRadius, Height);
        var source = BrepConverter.ToRecordWithRadialUses(original) with { Tolerance = Tolerance };
        var wall = source.Faces.IndexOf(source.Faces.Single(face => face.SurfaceLabel is ConeSurfaceRecord));
        var wallId = $"{Prefix}:face#{wall}";
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(source, Prefix))!;
        var model = document["model"]!;
        var support = Find(model, "surfaces", Text(Find(model, "faces", wallId), "surface"));
        AuthorAnalyticSupports(model, wallId, x);

        await CheckFrustum(CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document)), wallId, x, original);
        support["geometry"] = new JsonObject
        {
            ["kind"] = "transformed",
            ["basis"] = support["geometry"]!.DeepClone(),
            // Pinned near similarity from solidcore-cadir/src/tests.rs. Over the finite wall,
            // axial displacement is below 8e-14 and the radial change at a held height is below 3e-14.
            ["transform"] = new JsonArray(new JsonArray(1, 0, 0, 0), new JsonArray(0, 1, 0, 0), new JsonArray(0, 0, Stretch, 0)),
        };
        var payload = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(payload);
        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(payload);
        if (fits)
        {
            await CheckFrustum(strict, wallId, x, original);
            await CheckFrustum(recovery, wallId, x, original);
            return;
        }

        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        await Assert.That(strict.Failures.Single().Message).Contains("placement roundoff");
        await Assert.That(recovery.Failures.IsEmpty).IsTrue();
        var region = recovery.Regions.Single();
        var omission = region.OmittedFaces.Single();
        await Assert.That(omission.FaceId).IsEqualTo(wallId);
        await Assert.That(omission.Message).Contains("placement roundoff");
        await Assert.That(region.FaceOrigins.Contains(wallId)).IsFalse();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var caps = BrepConverter.ToKernel(region.Record, validateTopology: true);
        await Assert.That((caps.Faces.Length, caps.Edges.Length, caps.Vertices.Length)).IsEqualTo((2, 2, 2));
        await Assert.That(caps.IsManifoldSolid).IsFalse();
    }

    private static async Task CheckFrustum(CadIrGeometryImport result, string wallId, double x, Brep original)
    {
        await Assert.That(result.Failures.IsEmpty).IsTrue();
        var region = result.Regions.Single();
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(region.Record, validateTopology: true);
        var index = region.FaceOrigins.IndexOf(wallId);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var cone = region.Record.Faces[index].SurfaceLabel as ConeSurfaceRecord ??
            throw new InvalidOperationException("The imported wall must retain its exact cone label.");
        await Assert.That(cone).IsEqualTo(new ConeSurfaceRecord(
            new FrameRecord(new(x, 0, 0), new(1, 0, 0), new(0, 1, 0)), Radius, HalfAngle));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        var volume = Math.PI * Height / 3 * (Radius * Radius + Radius * TopRadius + TopRadius * TopRadius);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(volume).Within(Tolerance);
        var points = original.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet();
        await Assert.That(points.SetEquals(body.Vertices.ToArray().Select(vertex => vertex.Point))).IsTrue();
        await Assert.That(MeasureTrimLift(body, x)).IsLessThanOrEqualTo(Tolerance);
    }

    private static double MeasureTrimLift(Brep body, double x)
    {
        var maximum = 0d;
        for (var index = 0; index < body.Edges.Length; index++)
        {
            BrepEdgeId id = new(index);
            var edge = body.GetEdge(id);
            var radial = body.GetRadialEdgeUses(id);
            if (radial.Length != 2)
                return double.PositiveInfinity;

            foreach (var use in radial)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
                var net = face.Surface;
                var modeled = face.ModeledDomain ?? new Bounds2d(net.DomainU.Start, net.DomainV.Start, net.DomainU.End, net.DomainV.End);
                if (trim.Edge != id || trim.ParameterCurve is not { } guide ||
                    edge.Interval.Min < guide.DomainStart || edge.Interval.Max > guide.DomainEnd)
                    return double.PositiveInfinity;
                for (var station = 0; station <= 128; station++)
                {
                    var t = edge.Interval.Evaluate(station / 128d);
                    var side = station == 128 ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var uv = ReadUv(guide, t, side);
                    var held = edge.Curve.Evaluate(t, side);
                    Point3d surface;
                    var chartDebit = 0d;
                    if (face.Plane is { } plane)
                    {
                        surface = plane.Evaluate(uv.X, uv.Y);
                    }
                    else
                    {
                        var u = Math.Clamp(uv.X, Math.Max(modeled.Min.X, net.DomainU.Start), Math.Min(modeled.Max.X, net.DomainU.End));
                        var v = Math.Clamp(uv.Y, Math.Max(modeled.Min.Y, net.DomainV.Start), Math.Min(modeled.Max.Y, net.DomainV.End));
                        if ((uv.X != u || uv.Y != v) && !TryGetWallDebit(net, x, uv.X - u, uv.Y - v, out chartDebit))
                            return double.PositiveInfinity;
                        surface = net.Evaluate(u, v);
                    }
                    var gap = new Vector3d(held.X - surface.X, held.Y - surface.Y, held.Z - surface.Z).Length;
                    // Include a world-coordinate rounding reserve in this sampled witness.
                    var rounding = 64 * Math.ScaleB(1d, -52) *
                        (Math.Abs(held.X) + Math.Abs(surface.X) + Math.Abs(held.Y) + Math.Abs(surface.Y) +
                         Math.Abs(held.Z) + Math.Abs(surface.Z) + 1);
                    maximum = Math.Max(maximum, Math.BitIncrement(gap + chartDebit + rounding));
                }
            }
        }
        return maximum;
    }

    private static Point2d ReadUv(ICurve3d guide, double parameter, SplineKnotSide side)
    {
        if (guide is ICurve2d planar)
            return planar.Evaluate(parameter, side);
        var point = guide.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    private static bool TryGetWallDebit(BSplineSurface surface, double x, double du, double dv, out double debit)
    {
        debit = 0;
        if ((surface.DegreeU, surface.DegreeV) != (2, 1) ||
            surface.Weights.Length != surface.ControlPoints.Length)
            return false;
        foreach (var weight in surface.Weights)
            if (!(weight >= .5 && weight <= 1))
                return false;
        foreach (var pole in surface.ControlPoints)
        {
            var dx = Math.BitIncrement(Math.Abs(pole.X - x));
            var xy = Math.BitIncrement(dx + Math.Abs(pole.Y));
            if (!(Math.BitIncrement(xy + Math.Abs(pole.Z)) <= 16))
                return false;
        }
        var uSpan = MinimumBezierSpan(surface.KnotsU, surface.DegreeU);
        var vSpan = MinimumBezierSpan(surface.KnotsV, surface.DegreeV);
        if (!(uSpan > 0 && vSpan > 0))
            return false;
        var uExcursion = Math.BitIncrement(Math.BitIncrement(Math.Abs(du)) / uSpan);
        var vExcursion = Math.BitIncrement(Math.BitIncrement(Math.Abs(dv)) / vSpan);
        var relative = Math.BitIncrement(uExcursion + vExcursion);
        if (!(relative <= 1e-10))
            return false;
        // In this normalized window the tensor Bernstein absolute basis sum is <1.001 and
        // the absolute derivative sum in either axis is <5. The negative basis mass is <.0005,
        // so weights in [.5,1] leave the denominator >.49. The centered quotient-rule bound
        // 80/.49 + 16.016*5/.49^2 is <1024 for each partial per local span.
        debit = Math.BitIncrement(relative * 1024);
        return true;
    }

    private static double MinimumBezierSpan(ReadOnlySpan<double> knots, int degree)
    {
        var minimum = double.PositiveInfinity;
        for (var start = 0; start < knots.Length;)
        {
            var next = start + 1;
            while (next < knots.Length && knots[next] == knots[start])
                next++;
            if (next - start != (start == 0 || next == knots.Length ? degree + 1 : degree))
                return 0;
            if (next < knots.Length)
                minimum = Math.Min(minimum, Math.BitDecrement(knots[next] - knots[start]));
            start = next;
        }
        return double.IsFinite(minimum) ? minimum : 0;
    }

    private static void AuthorAnalyticSupports(JsonNode model, string wallId, double x)
    {
        foreach (var face in model["faces"]!.AsArray().OfType<JsonObject>())
        {
            var wall = Text(face, "id") == wallId;
            var surface = Find(model, "surfaces", Text(face, "surface"));
            var basis = surface["geometry"]!;
            if (Text(basis, "kind") == (wall ? "cone" : "plane"))
                continue;
            if (wall)
            {
                surface["geometry"] = new JsonObject
                {
                    ["kind"] = "cone", ["origin"] = Point(x, 0, 0), ["axis"] = Point(0, 0, 1),
                    ["ref_direction"] = Point(1, 0, 0), ["radius"] = Radius, ["ratio"] = 1, ["half_angle"] = HalfAngle,
                };
            }
            else
            {
                var z = Number(basis["poles"]!["rows"]![0]![0]!, "z");
                surface["geometry"] = new JsonObject
                {
                    ["kind"] = "plane", ["origin"] = Point(x, 0, z), ["normal"] = Point(0, 0, z == 0 ? -1 : 1),
                    ["u_axis"] = z == 0 ? Point(0, 1, 0) : Point(1, 0, 0),
                };
            }

            // The former pcurves use the former spline chart. Leave the authored spatial bounds
            // and let the actual CADIR importer recover each trim in the analytic carrier's chart.
            var loop = Text(face["loops"]!, "outer");
            foreach (var use in model["coedges"]!.AsArray().OfType<JsonObject>().Where(row => Text(row, "owner_loop") == loop))
            {
                if (use["pcurves"] is not JsonArray links)
                    continue;
                foreach (var link in links)
                    model["pcurves"]!.AsArray().Remove(Find(model, "pcurves", Text(link!, "pcurve")));
                use.Remove("pcurves");
            }
        }
    }

    private static JsonObject Find(JsonNode model, string table, string id) => model[table]!.AsArray().OfType<JsonObject>()
        .Single(row => Text(row, "id") == id);
    private static string Text(JsonNode row, string name) => row[name]!.GetValue<string>();
    private static double Number(JsonNode row, string name) => row[name]!.GetValue<double>();
    private static JsonObject Point(double x, double y, double z) => new() { ["x"] = x, ["y"] = y, ["z"] = z };
}
