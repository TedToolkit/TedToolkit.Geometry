using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicSceneCoverageTests
{
    [Test]
    [Arguments("same-depth")]
    [Arguments("behind")]
    [Arguments("hidden-duplicates")]
    [Arguments("gap")]
    [Arguments("tiled")]
    [Arguments("curved")]
    public async Task Should_preserve_native_visibility_and_coverage_for_each_placement(string name)
    {
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))
            [$"projected-coverage-{name}"];
        var view = Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out var frame)
            ? frame : throw new InvalidOperationException("The test frame is invalid.");
        var panel = Panel(4, 2);
        (Brep[] Definitions, OrthographicPlacement[] Placements) scene = name switch
        {
            "behind" => ([panel], [new(0), At(0, 0, 2)]),
            "hidden-duplicates" => ([BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(-1, -1, 0)), 6, 4), panel],
                [new(0), At(1, 0, 2), At(1, 0, 2)]),
            "gap" => ([Panel(1, 1), Panel(3, 1)], [new(0), At(0, 2, 0), new(1)]),
            "tiled" => ([Panel(1.5, 1), Panel(3, 1)], [new(0), At(0, 1.5, 0), new(1)]),
            "curved" => ([BrepPrimitives.CreateSphere(Frame3d.Identity, 2)], [new(0), new(0)]),
            _ => ([panel], [new(0), new(0)]),
        };
        var records = scene.Definitions.Select(BrepConverter.ToRecord).ToArray();
        var placements = scene.Placements.Select(p => new OrthographicPlacementRecord(p.Body, FrameConverter.ToRecord(p.Frame))).ToArray();
        var projection = OrthographicSceneOperations.Project(records, placements, FrameConverter.ToRecord(view));
        var lines = projection.Lines;
        await Assert.That(lines.Length).IsEqualTo((int)expected[0]);
        await Assert.That(lines.SelectMany(line => line.Pieces).Count(piece => piece.IsCovered)).IsEqualTo((int)expected[1])
            .Because(string.Join("; ", lines.Select(line => $"{line.Placement} {string.Join(", ", line.Pieces.Select(
                piece => $"{piece.Interval.Min:G5}–{piece.Interval.Max:G5} {piece.Visibility} covered={piece.IsCovered}"))}")));
        var cursor = 2;
        for (var placement = 0; placement < placements.Length; placement++)
        {
            var pieces = lines.Where(line => line.Placement == placement).SelectMany(line => line.Pieces).ToArray();
            foreach (var visibility in Enum.GetValues<OrthographicVisibility>())
            {
                var matching = pieces.Where(piece => piece.Visibility == visibility).ToArray();
                await Assert.That(matching.Length).IsEqualTo((int)expected[cursor++]).Because($"{name}, placement {placement}, {visibility}");
                await Assert.That(matching.Count(piece => piece.IsCovered)).IsEqualTo((int)expected[cursor++]);
            }
            await Assert.That(pieces.All(piece => piece.Interval.Length > 0 && piece.Geometry.Length > 0)).IsTrue();
        }

        if (name is "gap" or "tiled")
        {
            var longEdges = lines.Where(line => line.Placement == 2)
                .SelectMany(line => line.Pieces)
                .Where(piece => PlanarProfileConverter.ToKernel(piece.Geometry.Single()) is
                    PlanarCurvePiece.Segment { Geometry: ProfileLine line } && line.Start.Y == line.End.Y).ToArray();
            await Assert.That(longEdges.Length).IsEqualTo(2);
            await Assert.That(longEdges.All(piece => piece.IsCovered == (name == "tiled"))).IsTrue();
        }
        if (name == "curved")
            await Assert.That(lines.All(line => line.Pieces is [var piece] &&
                PlanarProfileConverter.ToKernel(piece.Geometry.Single()) is PlanarCurvePiece.Circle { Radius: 2 })).IsTrue();
    }

    private static Brep Panel(double width, double height) => BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, width, height);

    private static OrthographicPlacement At(int body, double x, double z) => new(body, Frame3d.Identity.Translate(new(x, 0, z)));
}
