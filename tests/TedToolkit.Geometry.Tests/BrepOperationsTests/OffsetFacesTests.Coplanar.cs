namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    /// <summary>Compares raised and recessed face fragments with the native step after redundant-edge cleanup.</summary>
    [Test]
    [Arguments("left-up", "left", 1d, 2)]
    [Arguments("left-down", "left", -1d, 2)]
    [Arguments("right-up", "right", 1d, 2)]
    [Arguments("small-left-up", "left", 2d, 2)]
    [Arguments("interior-up", "interior", 1.5, 4)]
    [Arguments("interior-down", "interior", -1.5, 4)]
    [Arguments("adjacent-up", "adjacent", 1d, 2)]
    [Arguments("disjoint-down", "disjoint", -1d, 4)]
    [Arguments("both-up", "both", 1d, 0)]
    public async Task Should_close_each_step_around_a_selected_footprint(string scenario, string selection, double distance,
        int expectedCorners)
    {
        var small = scenario == "small-left-up";
        var (source, selected) = PartitionedTop(selection, small);
        var expected = (await NativeFaceSteps())[scenario];
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(expected[7]).IsGreaterThanOrEqualTo(expected[1]);
        var body = await Compare(source, selected, distance, [.. expected[..7], .. expected[10..]]);
        await Assert.That(CountStepCorners(body, small ? 10 : 20, distance)).IsEqualTo(expectedCorners);
    }

    /// <summary>Preserves the stationary center when the selected surrounding face has a hole.</summary>
    [Test]
    public async Task Should_sweep_the_hole_as_part_of_the_selected_boundary()
    {
        var (source, selected) = PartitionedTop("outside");
        var body = source.OffsetFaces(selected, 1.5);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(50700d).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(9250d).Within(1e-6);
        await Assert.That(CountStepCorners(body, 20, 1.5)).IsEqualTo(4);
    }

    /// <summary>Refuses a recess through the bottom of the stock.</summary>
    [Test]
    public async Task Should_refuse_a_step_through_the_floor()
    {
        var (source, selected) = PartitionedTop("left");
        var expected = (await NativeFaceSteps())["through-floor"];
        await Assert.That(expected[0]).IsEqualTo(0d);
        await Assert.That(expected[1]).IsEqualTo(1d);
        await Assert.That(() => source.OffsetFaces(selected, -25)).Throws<InvalidOperationException>();
    }

    private static (Brep Body, BrepFaceId[] Selected) PartitionedTop(string selection, bool small = false)
    {
        var (width, depth, height, split) = small ? (40d, 30d, 10d, 20d) : (60d, 40d, 20d, 30d);
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, width, depth, height);
        if (selection is "interior" or "outside")
            Imprint(new(15, 10, height / 2), 30, 20);
        else
            foreach (var at in selection is "adjacent" or "disjoint" ? new[] { 20d, 40d } : [split])
                Imprint(new(at, -1, height / 2), width, depth + 2);

        return (body, SelectPlanarStep(body, selection, height, width, split));

        void Imprint(Vector3d start, double length, double span)
        {
            var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(start), length, span, height);
            body = BrepStitcher.ImprintPlanarBooleanPair(body, cutter, CancellationToken.None)?.First.Body ??
                throw new InvalidOperationException("The split stock could not be imprinted.");
        }
    }

    private static BrepFaceId[] SelectPlanarStep(Brep body, string selection, double height, double width, double split)
    {
        var selected = Enumerable.Range(0, body.Faces.Length).Select(index => new BrepFaceId(index)).Where(id =>
        {
            var bounds = body.GetFaceBounds(id, modelTolerance: 0);
            if (Math.Abs(bounds.Min.Z - height) > 1e-8 || Math.Abs(bounds.Max.Z - height) > 1e-8)
                return false;
            return selection switch
            {
                "left" => bounds.Max.X <= split + 1e-8,
                "right" => bounds.Min.X >= split - 1e-8,
                "interior" => bounds.Min.X > 1e-8 && bounds.Max.X < width - 1e-8,
                "outside" => body.GetFace(id).Loops.Length == 2,
                "adjacent" => bounds.Max.X <= 40 + 1e-8,
                "disjoint" => bounds.Max.X <= 20 + 1e-8 || bounds.Min.X >= 40 - 1e-8,
                _ => true,
            };
        }).ToArray();
        var expected = selection is "adjacent" or "disjoint" or "both" ? 2 : 1;
        if (selected.Length != expected)
            throw new InvalidOperationException("The imprint did not produce the requested test faces.");
        return selected;
    }

    private static int CountStepCorners(Brep body, double height, double distance)
    {
        var lower = Math.Min(height, height + distance);
        var upper = Math.Max(height, height + distance);
        return body.Edges.ToArray().Count(edge =>
        {
            var a = body.GetVertex(edge.StartVertex!.Value).Point;
            var b = body.GetVertex(edge.EndVertex!.Value).Point;
            return Math.Abs(a.X - b.X) < 1e-8 && Math.Abs(a.Y - b.Y) < 1e-8 &&
                Math.Abs(Math.Min(a.Z, b.Z) - lower) < 1e-8 && Math.Abs(Math.Max(a.Z, b.Z) - upper) < 1e-8;
        });
    }

    private static Task<IReadOnlyDictionary<string, double[]>> NativeFaceSteps() =>
        SolidCoreReference.ReadObservations("coplanar_face_steps", "TEDTOOLKIT_COPLANAR_FACE_STEPS_REFERENCE");
}
