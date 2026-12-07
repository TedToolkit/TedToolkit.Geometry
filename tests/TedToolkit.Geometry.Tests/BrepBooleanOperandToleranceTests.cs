namespace TedToolkit.Geometry.Tests;

internal sealed class BrepBooleanOperandToleranceTests
{
    [Test]
    [Arguments("short-edge", .005, .000125, false, false, true)]
    [Arguments("fine-zone", .005, .0008, true, false, true)]
    [Arguments("below-floor", .0002, .000125, false, false, false)]
    [Arguments("relative-floor", .005, .000125, false, false, false)]
    [Arguments("invalid-trial", .005, .000125, false, true, false)]
    public async Task Should_match_the_native_operand_zones_and_keep_the_original_operands(string key,
        double coarseZone, double fineZone, bool swap, bool broken, bool changed)
    {
        var local = key switch
        {
            "short-edge" => (.000373, .000372),
            "below-floor" or "relative-floor" => (.00005, .00003),
            _ => (.001, .001),
        };
        var coarse = MakeBox(Frame3d.Identity, 20, 20, 5, coarseZone, local, broken);
        var fine = MakeBox(Frame3d.Identity.Translate(new(1, 1, 3)), .003, 3, 4, fineZone);
        var (a, b) = swap ? Brep.MatchBooleanOperandTolerances(fine, coarse) : Brep.MatchBooleanOperandTolerances(coarse, fine);
        var (preparedCoarse, preparedFine) = swap ? (b, a) : (a, b);
        var values = new[] { preparedCoarse.Tolerance, preparedFine.Tolerance, preparedCoarse.Vertices[0].Tolerance,
            preparedCoarse.Edges[0].Tolerance, preparedCoarse.Vertices.ToArray().Max(vertex => vertex.Tolerance),
            preparedCoarse.Edges.ToArray().Max(edge => edge.Tolerance) };
        var expected = (await CurvatureSampleReference.Read())[$"brep-operand-tolerance-{key}"];
        await SurfaceControlNetEditTests.CheckValues(values, expected, 1e-12);
        await Assert.That(ReferenceEquals(preparedCoarse, coarse)).IsEqualTo(!changed);
        await Assert.That(ReferenceEquals(preparedFine, fine)).IsTrue();
        await Assert.That(coarse.Tolerance).IsEqualTo(coarseZone);
        await Assert.That(coarse.Vertices[0].Tolerance).IsEqualTo(local.Item1);
        await Assert.That(coarse.Edges[0].Tolerance).IsEqualTo(local.Item2);
        if (changed)
        {
            await Assert.That(preparedCoarse.GetMaterialCensus()).IsEqualTo((1, 0));
            await Assert.That(preparedCoarse.Vertices.SequenceEqual(coarse.Vertices)).IsTrue();
            await Assert.That(preparedCoarse.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        }
    }

    [Test]
    public async Task Should_return_unchanged_operands_with_equal_zones_and_observe_cancellation()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var other = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 0, 0)), 2, 3, 4);
        var pair = Brep.MatchBooleanOperandTolerances(body, other);
        await Assert.That(ReferenceEquals(pair.First, body) && ReferenceEquals(pair.Second, other)).IsTrue();
        using var cancel = new CancellationTokenSource();
        cancel.Cancel();
        await Assert.That(() => Brep.MatchBooleanOperandTolerances(body, other, cancel.Token)).Throws<OperationCanceledException>();
    }

    private static Brep MakeBox(Frame3d frame, double width, double depth, double height, double tolerance,
        (double Vertex, double Edge)? sample = null, bool broken = false)
    {
        var body = BrepPrimitives.CreateBox(frame, width, depth, height);
        var vertices = body.Vertices.ToArray().Select(vertex => vertex with { Tolerance = tolerance }).ToArray();
        var edges = body.Edges.ToArray().Select(edge => edge with { Tolerance = tolerance }).ToArray();
        if (sample is { } local)
        {
            vertices[0] = vertices[0] with { Tolerance = local.Vertex };
            edges[0] = edges[0] with { Tolerance = local.Edge };
        }
        if (broken)
            vertices[0] = vertices[0] with { Point = vertices[1].Point };
        return new(vertices, edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray(), tolerance);
    }
}
