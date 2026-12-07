using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class MixedCornerSideRolesTests
{
    [Test]
    public async Task Should_end_a_native_mixed_round_on_the_cylindrical_host_cap()
    {
        const string fixture = "mixed_corner_curved_cap";
        const string variable = "TEDTOOLKIT_MIXED_CORNER_CURVED_CAP_REFERENCE";
        const double tolerance = 1e-5;
        var (source, observations) = await SolidCoreReference.ReadRecord(fixture, variable, "curved-cap-source");
        var (open, _) = await SolidCoreReference.ReadRecord(fixture, variable, "curved-cap-open");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(source), validateTopology: true);
        var native = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(open), validateTopology: true);
        var expected = observations["curved-cap"];
        var corner = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => body.GetVertex(id).Point.OffsetFrom(new(60, 20, 10)).Length < 1e-7);
        var a = EdgeThrough(body, corner, new(50, 20, 10));
        var b = EdgeThrough(body, corner, new(60, 30, 10));
        var resolved = ExactRoundBuilder.TryGetMixedCornerSideRoles(body, a, b, out var roles);
        await Assert.That(resolved).IsTrue();
        var (first, second) = ReadNotchRoundSupports(2, 2, reverseCharts: true);
        var cut = ExactRoundBuilder.TryCreateMixedCornerOpenShell(body, roles, first, second, out var opening, tolerance);
        await Assert.That(cut).IsTrue();
        var shell = opening!.Body;
        await Assert.That(shell.Faces.Length).IsEqualTo(native.Faces.Length);
        await Assert.That(shell.Edges.Length).IsEqualTo(native.Edges.Length);
        await Assert.That(shell.Vertices.Length).IsEqualTo(native.Vertices.Length);

        var (_, expectedRib) = ReadCurvedCapRib(native);
        var (id, rib) = ReadCurvedCapRib(shell);
        var uses = shell.GetRadialEdgeUses(id).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        for (var station = 1; station < 9; station++)
        {
            var t = rib.Interval.Evaluate(station / 9d);
            var p = rib.Curve.Evaluate(t);
            var drop = expectedRib.Curve.DropPoint(p,
                new(InitialParameter: expectedRib.Interval.Midpoint), expectedRib.Interval).Solution;
            await Assert.That(drop is { } hit && hit.Distance < 5 * tolerance).IsTrue();
            foreach (var use in uses)
            {
                var valid = shell.TryGetEdgeUseFaceFrame(use, t, new(use.Face, false), out var frame);
                await Assert.That(valid).IsTrue();
                var uv = frame.SurfaceParameters;
                await Assert.That(shell.GetFace(use.Face).Surface.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length)
                    .IsLessThan(tolerance);
            }
        }

        var inserted = ExactRoundBuilder.TryInsertMixedRound(body, new(b, 2), new(a, 2), out var solid, tolerance);
        await Assert.That(inserted).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(solid.Faces.Length).IsEqualTo((int)expected[14]);
        await Assert.That(solid.GetVolume()).IsEqualTo(expected[13]).Within(.03);
        BrepConverter.ToRecord(solid).ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static (BrepEdgeId Id, BrepEdge Edge) ReadCurvedCapRib(Brep body)
    {
        return Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Select(id => (Id: id, Edge: body.GetEdge(id))).Single(item =>
            {
                if (item.Edge.StartVertex is not { } start || item.Edge.EndVertex is not { } end)
                    return false;
                var a = body.GetVertex(start).Point;
                var b = body.GetVertex(end).Point;
                return a.Y > 30 && b.Y > 30 && a.X > 55 && b.X > 55 &&
                    Math.Abs(Math.Min(a.Z, b.Z) - 8) < 1e-6 && Math.Abs(Math.Max(a.Z, b.Z) - 10) < 1e-6;
            });
    }
}
