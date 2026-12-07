using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    public async Task Should_insert_the_spherical_setback_and_keep_both_native_seam_uses()
    {
        const string fixture = "setback_spherical";
        const string variable = "TEDTOOLKIT_SETBACK_SPHERICAL_REFERENCE";
        var (source, reference) = await SolidCoreReference.ReadRecord(fixture, variable, "sphere-raw");
        var (shell, _) = await SolidCoreReference.ReadRecord(fixture, variable, "sphere-insertion-prepared");
        var nativeBoundary = await ReadCurvedGraphFixture();
        var tolerance = nativeBoundary["sphere-tolerance"][0];
        var body = ReadLimitSource(source, reference["sphere-edge-tolerances"]);
        var vertex = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length).Single(i =>
            body.Vertices[i].Point.OffsetFrom(new(4, 4, Math.Sqrt(68))).Length < 1e-9));
        var incident = new BrepEdgeRound[3];
        double[] radii = [1.5, 2, 2.5];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                continue;
            var at = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var index = Math.Abs(at.X - 4) > 1e-9 ? 2 : Math.Abs(at.Y - 4) > 1e-9 ? 1 : 0;
            incident[index] = new(new(i), radii[index]);
        }
        var stations = reference["sphere-insertion-stations"].Chunk(3).Where(row => row[2] > 0).ToArray();
        await Assert.That(stations.Length).IsEqualTo(incident.Length);
        var distances = Array.ConvertAll(stations, row => row[2]);
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, incident, tolerance, out var prepared, distances)).IsTrue();
        for (var i = 0; i < incident.Length; i++)
        {
            await Assert.That(prepared!.Distances[i].Minimum).IsEqualTo(stations[i][0]).Within(tolerance);
            await Assert.That(prepared.Rooms[i]).IsEqualTo(stations[i][1]).Within(tolerance);
        }

        var rim = body.GetEdge(incident[1].Edge);
        var seam = rim.StartVertex == vertex ? rim.EndVertex : rim.StartVertex;
        var continuation = Enumerable.Range(0, body.Edges.Length).Single(i =>
        {
            var edge = body.Edges[i];
            return i != incident[1].Edge.Index && (edge.StartVertex == seam || edge.EndVertex == seam) &&
                Math.Abs(edge.Curve.Evaluate(edge.Interval.Midpoint).X - 4) < 1e-9;
        });
        BrepEdgeRound[] selected = [incident[2], new(new(continuation), incident[1].Radius), incident[0], incident[1]];
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, selected, out var solid, tolerance)).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        var expected = reference["sphere-insertion-closed"];
        await Assert.That(solid.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(solid.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(solid.Faces.Length).IsEqualTo((int)expected[2]);
        var kept = BrepConverter.ToKernel(SolidCoreBrepReference.Read(shell), validateTopology: true);
        await CheckNativeRetainedSetback(solid, kept, tolerance);
        var sharedSeam = Enumerable.Range(0, solid.Edges.Length).Single(i =>
        {
            var uses = solid.GetRadialEdgeUses(new(i));
            return uses.Length == 2 && uses[0].Face == uses[1].Face && solid.GetFace(uses[0].Face).SurfaceLabel is SphereFaceLabel;
        });
        var seamUses = solid.GetRadialEdgeUses(new(sharedSeam)).ToArray();
        var sphericalFace = solid.GetFace(seamUses[0].Face);
        var sphericalLoop = solid.GetLoop(sphericalFace.Loops[seamUses[0].LoopIndex]);
        var meridians = seamUses.Select(use =>
        {
            var trim = sphericalLoop.GetTrim(use.TrimIndex).ParameterCurve;
            return trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, .5)).X;
        }).Order().ToArray();
        await Assert.That(meridians[0]).IsEqualTo(sphericalFace.Surface.DomainU.Start).Within(1e-12);
        await Assert.That(meridians[1]).IsEqualTo(sphericalFace.Surface.DomainU.End).Within(1e-12);
        var poleTrim = Enumerable.Range(0, sphericalLoop.TrimCount).Select(sphericalLoop.GetTrim).Single(trim => trim.SingularVertex.HasValue);
        var uv = poleTrim.ParameterCurve.Evaluate(.5);
        var pole = solid.GetVertex(poleTrim.SingularVertex!.Value).Point;
        await Assert.That(sphericalFace.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(pole).Length).IsLessThan(tolerance);

        var faceAreas = Enumerable.Range(0, solid.Faces.Length).Select(i => solid.GetFaceArea(new(i), 1e-7)).Order().ToArray();
        var nativeAreas = reference["sphere-insertion-face-areas"].Order().ToArray();
        for (var i = 0; i < nativeAreas.Length; i++)
            await Assert.That(faceAreas[i]).IsEqualTo(nativeAreas[i]).Within(2e-4);
        await CheckClosedSetbackExchange(solid, expected);
    }
}
