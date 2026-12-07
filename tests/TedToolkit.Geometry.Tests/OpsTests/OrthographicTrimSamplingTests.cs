using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicTrimSamplingTests
{
    private static readonly Frame3d Below = Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out var frame)
        ? frame : throw new InvalidOperationException("The trim sampling view is invalid.");

    [Test]
    [Arguments("coarse")]
    [Arguments("default")]
    [Arguments("fine")]
    public async Task Should_match_native_visibility_on_both_sides_of_a_sampled_circle(string name)
    {
        var expected = (await Native())[$"projected-trim-samples-{name}"];
        var samples = (int)expected[0];
        var sag = 20 * Math.Pow(Math.Sin(Math.PI / (32 * samples)), 2);
        await Assert.That(expected[1]).IsEqualTo(sag).Within(1e-12);
        var options = name == "default" ? default : new OrthographicSceneOptions { TrimSamplesPerSpan = samples };
        var definitions = new Brep[]
        {
            BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 10),
            Probe(9.98, .02),
            Probe(7.08, 7.08),
            Probe(4, 0),
        };
        var frames = Enumerable.Repeat(Frame3d.Identity, definitions.Length).ToArray();
        await Compare(definitions, frames, Below, options, expected);

        // The sampled circle is reusable in its definition coordinates under a rigid placement.
        var moved = Frame3d.Identity.Rotate(new(0, 0, 1), .61).Translate(new(100, -250, 12));
        Array.Fill(frames, moved);
        await Compare(definitions, frames, Below.Then(moved), options, expected);
    }

    [Test]
    public async Task Should_refuse_sample_counts_outside_the_native_limits()
    {
        var expected = (await Native())["projected-trim-samples-limits"];
        await Assert.That(expected.All(value => value == 1)).IsTrue();
        foreach (var count in new[] { -1, 0, 4097 })
        {
            var error = await Assert.That(() => OrthographicScene.Project([], [], Below, new() { TrimSamplesPerSpan = count }))
                .Throws<ArgumentOutOfRangeException>();
            await Assert.That(error?.ParamName).IsEqualTo("options");
        }
    }

    private static async Task Compare(Brep[] definitions, Frame3d[] placements, Frame3d view,
        OrthographicSceneOptions options, double[] expected)
    {
        var records = definitions.Select(BrepConverter.ToRecord).ToArray();
        var frames = placements.Select((frame, index) => new OrthographicPlacementRecord(index, FrameConverter.ToRecord(frame))).ToArray();
        var drawing = OrthographicSceneOperations.Project(records, frames, FrameConverter.ToRecord(view), options);
        for (var i = 1; i < placements.Length; i++)
        {
            var line = drawing.Lines.Single(line => line.Placement == i &&
                line.Source is OrthographicSceneSource.Edge { Id.Index: 0 });
            await Assert.That(line.Pieces.Length).IsEqualTo((int)expected[2 * i]);
            await Assert.That(line.Pieces[0].Visibility).IsEqualTo((OrthographicVisibility)expected[2 * i + 1])
                .Because($"probe {i} at {expected[0]} trim samples");
        }
    }

    private static Brep Probe(double x, double y) =>
        BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(x, y, 2)), .002, .002);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
