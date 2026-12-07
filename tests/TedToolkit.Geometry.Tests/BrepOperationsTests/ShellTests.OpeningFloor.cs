using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    /// <summary>Distinguishes a retained floor beneath a side opening from a strip inside a continued base wall.</summary>
    [Test]
    [Arguments("rib-near")]
    [Arguments("rib-clear")]
    [Arguments("drafted-crossing")]
    [Arguments("drafted-clear")]
    public async Task Should_retain_only_the_cavity_floor_that_bounds_the_open_shell(string scenario)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("opening_floor_shells",
            "TEDTOOLKIT_OPENING_FLOOR_SHELLS_REFERENCE", scenario + "-input");
        var source = BrepConverter.FromSolidCoreRecord(raw);
        var native = observations[scenario];
        BrepFaceId[] openings = [new((int)native[0])];
        var result = BrepOperations.ShellWithHistory(source, -.5, openings);
        var body = ReadRoundTrip(result.Body);
        var measures = BrepOperations.Measure(result.Body, 1e-7);
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).Findings.Count).IsEqualTo(0);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        // The native continuation has backtracking slit edges. Those pairs enclose no area.
        await Assert.That(body.Edges.Length).IsEqualTo((int)(native[2] - native[6]));
        await Assert.That(body.Vertices.Length).IsEqualTo((int)(native[3] - native[7]));
        await Assert.That(measures.Volume).IsEqualTo(native[4]).Within(1e-8);
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[5]).Within(1e-8);
        await Assert.That(measures.Volume).IsEqualTo(OpeningFloorVolume(scenario)).Within(1e-8);

        result.History.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length),
            [new(source.Faces.Length, source.Edges.Length)]);
        var roles = new int[2 * source.Faces.Length + 1];
        foreach (var face in result.History.Faces)
        {
            if (face.Origins.IsEmpty)
                roles[^1]++;
            foreach (var origin in face.Origins)
            {
                await Assert.That(origin.Kind is BrepHistoryFaceOriginKind.Face or BrepHistoryFaceOriginKind.Offset).IsTrue();
                roles[2 * origin.Index + (origin.Kind == BrepHistoryFaceOriginKind.Offset ? 1 : 0)]++;
            }
        }
        await Assert.That(roles.SequenceEqual(observations["history-" + scenario].Select(value => (int)value))).IsTrue();
        await CheckOpeningEdgeOrigins(body, result.History, observations["edge-history-" + scenario]);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(source, -.5, openings)));

        if (scenario.StartsWith("rib", StringComparison.Ordinal))
        {
            var keepsFloor = scenario == "rib-near";
            await Assert.That(body.ClassifyPoint(new(.3, 10, 4.5)).Location)
                .IsEqualTo(keepsFloor ? BrepPointLocation.Face : BrepPointLocation.Region);
            await CheckOpenShellPoint(body, new(.3, 10, 4.25), outside: false);
            await CheckOpenShellPoint(body, new(.3, 10, 4.75), outside: keepsFloor);
        }
        else
        {
            await CheckOpenShellPoint(body, new(0, 2.65, -.49), outside: true);
            await CheckOpenShellPoint(body, new(0, 2.72, -.49), outside: scenario == "drafted-clear");
            if (scenario == "drafted-crossing")
                await Assert.That(body.Vertices.ToArray().All(vertex => vertex.Point.Z >= -1e-6 ||
                    Math.Abs(vertex.Point.Y) <= 2.7 + 1e-6 || Math.Abs(vertex.Point.Y) >= 3.2 - 1e-6)).IsTrue();
        }

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(result.Body, new BrepTessellationOptions(.01)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        await Assert.That(mesh.Volume).IsEqualTo(measures.Volume).Within(1e-8);
    }

    private static async Task CheckOpeningEdgeOrigins(Brep body, BrepHistory history, double[] native)
    {
        var remaining = Enumerable.Range(0, body.Edges.Length).ToHashSet();
        for (var i = 0; i < native.Length;)
        {
            Point3d a = new(native[i], native[i + 1], native[i + 2]);
            Point3d b = new(native[i + 3], native[i + 4], native[i + 5]);
            var count = (int)native[i + 6];
            i += 7;
            var expected = native.AsSpan(i, count).ToArray().Select(value => (int)value).Order();
            i += count;
            var matches = remaining.Where(index => Matches(body.GetEdge(new(index)), a, b)).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1).Because($"native edge {a} to {b}");
            var match = matches.Single();
            remaining.Remove(match);
            var actual = history.Edges[match].Origins.Cast<BrepHistoryEdgeOrigin.Edge>().Select(origin => origin.EdgeIndex).Order();
            await Assert.That(actual.SequenceEqual(expected)).IsTrue().Because($"native edge {a} to {b}");
        }
        await Assert.That(remaining.Count).IsEqualTo(0);

        bool Matches(BrepEdge edge, Point3d a, Point3d b)
        {
            var start = body.GetVertex(edge.StartVertex!.Value).Point;
            var end = body.GetVertex(edge.EndVertex!.Value).Point;
            return (Near(start, a) && Near(end, b)) || (Near(start, b) && Near(end, a));
        }

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-7;
    }

    private static async Task CheckOpenShellPoint(Brep body, Point3d point, bool outside)
    {
        var location = body.ClassifyPoint(point, includeBoundary: false);
        await Assert.That(location.Region.HasValue).IsTrue();
        await Assert.That(body.GetRegion(location.Region!.Value).IsExterior).IsEqualTo(outside);
    }

    private static double OpeningFloorVolume(string scenario)
    {
        const double bossVolume = 104d / 3;
        var a = 3 - .5 * Math.Sqrt(2);
        var top = a - 2;
        var bottom = a + .5;
        var draftCavity = 4d / 3 * (bottom * bottom * bottom - top * top * top);
        if (scenario == "drafted-crossing")
        {
            const double side = 2.7;
            var truncatedCavity = 2 * side * (bottom * bottom - side * side) + 4d / 3 * (side * side * side - top * top * top);
            return 16 * 6.4 * 4 + bossVolume - 243 - truncatedCavity;
        }
        return scenario == "drafted-clear" ? 16 * 8 * 4 + bossVolume - 315 - draftCavity : 587.5;
    }
}
