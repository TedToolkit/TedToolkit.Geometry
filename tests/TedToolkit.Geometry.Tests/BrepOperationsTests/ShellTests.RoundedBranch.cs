using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    /// <summary>Compares the complete inward shell of a rounded boss with a nearby or clear base wall.</summary>
    [Test]
    [Arguments("round-crossing", true)]
    [Arguments("round-clear", false)]
    public async Task Should_continue_the_cylindrical_wall_until_it_meets_the_displaced_round(string scenario, bool crosses)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("rounded_opening_shells",
            "TEDTOOLKIT_ROUNDED_OPENING_SHELLS_REFERENCE", scenario + "-input");
        var source = BrepConverter.FromSolidCoreRecord(raw);
        var native = observations[scenario];
        BrepFaceId[] open = [new((int)native[0])];
        var result = BrepOperations.ShellWithHistory(source, -.5, open);
        var body = ReadRoundTrip(result.Body);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).Findings.Count).IsEqualTo(0);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[3]);
        var measures = BrepOperations.Measure(result.Body, 1e-7);
        await Assert.That(measures.Volume).IsEqualTo(native[4]).Within(3e-7);
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[5]).Within(5e-7);
        await Assert.That(JsonSerializer.Serialize(result.Body)).IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(source, -.5, open)));

        await CheckOpenShellPoint(body, new(4.47, 0, -.49), outside: crosses);
        await CheckOpenShellPoint(body, new(4.55, 0, -.49), outside: false);
        await CheckOpenShellPoint(body, new(4.47, 0, -.43), outside: false);
        await CheckOpenShellPoint(body, new(crosses ? 2.5 : 1.5, 0, 5), outside: true);
        await CheckOpenShellPoint(body, new(0, 0, -10.1), outside: true);
        await Assert.That(body.Vertices.ToArray().All(vertex => vertex.Point.Z >= -1e-6 ||
            double.Hypot(vertex.Point.X, vertex.Point.Y) <= 4.5 + 1e-6 ||
            double.Hypot(vertex.Point.X, vertex.Point.Y) >= 5 - 1e-6)).IsTrue();

        await CheckRoundedOpeningHistory(result.History, body, source, observations["face-origins-" + scenario],
            observations["edge-origins-" + scenario]);
        var boundaryMesh = BrepTessellator.Tessellate(result.Body, new BrepTessellationOptions(.01));
        await CheckMeshBoundary(HollowCylinderTests.MeasureMesh(boundaryMesh));
        var refined = BrepTessellator.Tessellate(result.Body, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var refinedMeasures = HollowCylinderTests.MeasureMesh(refined);
        await CheckMeshBoundary(refinedMeasures);
        await Assert.That(refinedMeasures.Volume).IsEqualTo(native[4]).Within(1);
    }

    /// <summary>Checks that rigid placement preserves the cross-wall continuation and its measures.</summary>
    [Test]
    public async Task Should_shell_the_curved_wall_in_a_rotated_and_translated_frame()
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("rounded_opening_shells",
            "TEDTOOLKIT_ROUNDED_OPENING_SHELLS_REFERENCE", "round-crossing-input");
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw));
        var placement = Transform3d.Identity.Rotate(new(1, .5, .25), .63).Translate(new(10, -13, 23));
        var native = observations["round-crossing"];
        var result = source.Transform(placement).Shell(-.5, [new((int)native[0])]);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).Findings.Count).IsEqualTo(0);
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[3]);
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(native[4]).Within(3e-7);
        await Assert.That(result.GetSurfaceArea(1e-7)).IsEqualTo(native[5]).Within(5e-7);
    }

    /// <summary>Preserves the native refusal when the displaced circular boundaries only touch.</summary>
    [Test]
    public async Task Should_refuse_the_round_that_just_touches_the_inset_cylinder()
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("rounded_opening_shells",
            "TEDTOOLKIT_ROUNDED_OPENING_SHELLS_REFERENCE", "round-touch-input");
        var source = BrepConverter.FromSolidCoreRecord(raw);
        var native = observations["touch-refusal"];
        await Assert.That(native[1]).IsEqualTo(1d);
        await Assert.That(() => BrepOperations.Shell(source, -.5, [new((int)native[0])])).Throws<BrepOffsetWallsTouchException>();
    }

    private static async Task CheckRoundedOpeningHistory(BrepHistory history, Brep body, BrepRecord source,
        double[] nativeFaces, double[] nativeEdges)
    {
        history.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var roles = history.Faces.Select(face => face.Origins.IsEmpty ? -1 : Role(face.Origins.Single())).ToArray();
        await Assert.That(roles.Order().SequenceEqual(nativeFaces.Select(value => (int)value).Order())).IsTrue();
        var remaining = Enumerable.Range(0, body.Edges.Length).ToHashSet();
        for (var i = 0; i < nativeEdges.Length;)
        {
            Point3d a = new(nativeEdges[i], nativeEdges[i + 1], nativeEdges[i + 2]);
            Point3d b = new(nativeEdges[i + 3], nativeEdges[i + 4], nativeEdges[i + 5]);
            var expectedRoleA = (int)nativeEdges[i + 6];
            var expectedRoleB = (int)nativeEdges[i + 7];
            var count = (int)nativeEdges[i + 8];
            i += 9;
            var matches = remaining.Where(Matches).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1).Because($"native edge {a} to {b}");
            var match = matches.Single();
            remaining.Remove(match);
            var origins = history.Edges[match].Origins.Cast<BrepHistoryEdgeOrigin.Edge>().Select(origin => origin.EdgeIndex).Order();
            await Assert.That(origins.SequenceEqual(nativeEdges.AsSpan(i, count).ToArray().Select(value => (int)value).Order())).IsTrue();
            i += count;

            bool Matches(int index)
            {
                var id = new BrepEdgeId(index);
                var edge = body.GetEdge(id);
                var start = body.GetVertex(edge.StartVertex!.Value).Point;
                var end = body.GetVertex(edge.EndVertex!.Value).Point;
                if (!((Near(a, start) && Near(b, end)) || (Near(a, end) && Near(b, start))))
                    return false;
                var uses = body.GetRadialEdgeUses(id);
                var first = roles[uses[0].Face.Index];
                var second = roles[uses[1].Face.Index];
                return (first == expectedRoleA && second == expectedRoleB) || (first == expectedRoleB && second == expectedRoleA);
            }
        }
        await Assert.That(remaining.Count).IsEqualTo(0);

        static int Role(BrepHistoryFaceOrigin origin) => 2 * origin.Index + (origin.Kind == BrepHistoryFaceOriginKind.Offset ? 1 : 0);
        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-7;
    }

    private static async Task CheckMeshBoundary(HollowCylinderTests.MeshObservation mesh)
    {
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        await Assert.That(mesh.Volume).IsGreaterThan(0);
    }
}
