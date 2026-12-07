using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("narrowing")]
    [Arguments("widening")]
    public async Task Should_insert_the_native_round_with_a_transverse_conical_end(string name)
    {
        const string fixture = "transverse_cone_round_end";
        const string variable = "TEDTOOLKIT_TRANSVERSE_CONE_ROUND_END_REFERENCE";
        const double tolerance = 1e-5;
        var (source, observations) = await SolidCoreReference.ReadRecord(fixture, variable, $"{name}-source");
        var (target, _) = await SolidCoreReference.ReadRecord(fixture, variable, $"{name}-solid");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(source), validateTopology: true);
        var reference = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(target), validateTopology: true);
        var id = FindEdge(body, point => Math.Abs(point.Y + 5) < tolerance && Math.Abs(point.Z - 10) < tolerance, closed: false);
        var success = ExactRoundBuilder.TryInsertOpenRound(body, id, 2, out var solid, out var round, tolerance);
        await Assert.That(success).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(solid!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var reopened = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = observations[name];
        await Assert.That(reopened.IsManifoldSolid).IsTrue();
        await Assert.That(reopened.Faces.Length).IsEqualTo((int)expected[1]);
        await Assert.That(reopened.Edges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(reopened.Vertices.Length).IsEqualTo((int)expected[3]);
        await Assert.That(reopened.GetVolume(1e-8)).IsEqualTo(expected[0]).Within(.003);

        var ribId = FindConicalEndRib(reopened);
        var native = reference.GetEdge(FindConicalEndRib(reference));
        var rib = reopened.GetEdge(ribId);
        var uses = reopened.GetRadialEdgeUses(ribId).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses.Any(use => use.Face == round)).IsTrue();
        for (var i = 0; i <= 16; i++)
        {
            var t = rib.Interval.Evaluate(i / 16d);
            var point = rib.Curve.Evaluate(t);
            var match = native.Curve.DropPoint(point, new(InitialParameter: native.Interval.Midpoint), native.Interval).Solution;
            await Assert.That(match is { } hit && hit.Distance < 5 * tolerance).IsTrue();
            foreach (var use in uses)
            {
                var face = reopened.GetFace(use.Face);
                var trim = reopened.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                var uv = AtFraction(trim, i / 16d);
                await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
            }
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.035)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    private static BrepEdgeId FindConicalEndRib(Brep body)
    {
        return Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            var a = body.GetVertex(start).Point;
            var b = body.GetVertex(end).Point;
            return Math.Min(a.X, b.X) > 15 && (IsContact(a, -5, 8) && IsContact(b, -3, 10) ||
                IsContact(b, -5, 8) && IsContact(a, -3, 10));
        });

        static bool IsContact(Point3d p, double y, double z) => Math.Abs(p.Y - y) < 2e-5 && Math.Abs(p.Z - z) < 2e-5;
    }
}
