namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    public async Task Should_prepare_conical_setback_sections_from_the_native_frustum()
    {
        const string name = "cone-frustum";
        var (record, native) = await SolidCoreReference.ReadRecord("setback_conical_preparation",
            "TEDTOOLKIT_SETBACK_CONICAL_PREPARATION_REFERENCE", "cone-frustum-raw");
        var body = ReadLimitSource(record, native["cone-frustum-edge-tolerances"]);
        var (vertex, selected) = ReadConicalSetbackGuides(body);

        var distances = native["cone-frustum-stations"].Chunk(3).Where(row => row[2] > 0).ToArray();
        var tolerance = native["cone-frustum-tolerance"][0];
        await Assert.That(distances.Length).IsEqualTo(selected.Length);
        var requested = Array.ConvertAll(distances, row => row[2]);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selected, tolerance, out var prepared, requested)).IsTrue();
        for (var i = 0; i < selected.Length; i++)
        {
            await Assert.That(prepared!.Distances[i].Minimum).IsEqualTo(distances[i][0]).Within(tolerance);
            await Assert.That(prepared.Setbacks[i]).IsEqualTo(requested[i]).Within(1e-9);
        }

        var (_, nativeRounds) = ReadCurvedGraphInputs(native, name, Transform3d.Identity);
        var reference = nativeRounds.Select(round => (Round: round, Section: SetbackCorner.ReadEndSection(round, 1))).ToArray();
        var matched = new HashSet<int>();
        foreach (var round in prepared!.Rounds)
        {
            var actual = SetbackCorner.ReadEndSection(round, 1);
            var start = actual.Position.Evaluate(0);
            var end = actual.Position.Evaluate(1);
            var index = Enumerable.Range(0, reference.Length).Single(i =>
                Ends(reference[i].Section.Position, start, end) || Ends(reference[i].Section.Position, end, start));
            await Assert.That(matched.Add(index)).IsTrue();
            var expected = reference[index];
            var reverse = !Ends(expected.Section.Position, start, end);
            foreach (var parameter in new[] { 0, .25, .5, .75, 1 })
            {
                var nativeParameter = reverse ? 1 - parameter : parameter;
                var point = actual.Position.Evaluate(parameter);
                await Assert.That(point.OffsetFrom(expected.Section.Position.Evaluate(nativeParameter)).Length).IsLessThan(tolerance);
                await Assert.That(TowardCorner(actual, round.CornerAbove, parameter).AngleTo(
                    TowardCorner(expected.Section, expected.Round.CornerAbove, nativeParameter))).IsLessThan(1e-4);
            }
        }

        var boundary = SetbackCurvedBoundary.Create(prepared.Faces, prepared.Rounds, tolerance);
        var fill = SetbackCurvedGraph.Create(boundary, tolerance);
        await Assert.That(fill).IsNotNull();
        await Assert.That(fill!.Patches.Length).IsEqualTo(6);

        bool Ends(HomogeneousBSplineCurve curve, Point3d first, Point3d second) =>
            curve.Evaluate(0).OffsetFrom(first).Length < tolerance && curve.Evaluate(1).OffsetFrom(second).Length < tolerance;
    }

    private static (BrepVertexId Vertex, BrepEdgeRound[] Guides) ReadConicalSetbackGuides(Brep body)
    {
        var corner = new Point3d(0, 10 - 6 * Math.Tan(Math.PI / 6), 6);
        var vertex = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length)
            .Single(i => body.Vertices[i].Point.OffsetFrom(corner).Length < 1e-8));
        var selected = new BrepEdgeRound[3];
        double[] radii = [1.25, 1.5, 2];
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.StartVertex != vertex && edge.EndVertex != vertex)
                continue;
            var point = edge.Curve.Evaluate(edge.Interval.Midpoint);
            var index = Math.Abs(point.Z - corner.Z) > 1e-8 ? 1 : Math.Abs(point.X) < 1e-8 ? 0 : 2;
            selected[index] = new(new(i), radii[index]);
        }
        return (vertex, selected);
    }
}
