using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    [Test]
    [Arguments("top-out", 1d)]
    [Arguments("top-in", -1d)]
    [Arguments("side-out", 2d)]
    [Arguments("top-and-side", 1d)]
    [Arguments("boss-out", 1d)]
    [Arguments("boss-in", -1d)]
    [Arguments("boss-in-deeper", -3d)]
    public async Task Should_preserve_each_source_on_a_followed_round(string scenario, double distance)
    {
        const string fixture = "followed_face_rounds";
        const string variable = "TEDTOOLKIT_FOLLOWED_FACE_ROUNDS_REFERENCE";
        var (input, native) = await SolidCoreReference.ReadRecord(fixture, variable, $"{scenario}-stock");
        var (output, _) = await SolidCoreReference.ReadRecord(fixture, variable, $"{scenario}-moved");
        var source = SolidCoreBrepReference.Read(input);
        var stock = BrepConverter.ToKernel(source);
        var expected = BrepConverter.ToKernel(SolidCoreBrepReference.Read(output));
        BrepFaceId[] selected;
        if (scenario.StartsWith("boss-", StringComparison.Ordinal))
        {
            selected = [new(Enumerable.Range(0, stock.Faces.Length).Single(i =>
                stock.Faces[i].Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d))];
        }
        else if (scenario == "side-out")
            selected = [FindFace(stock, point => Math.Abs(point.X - 40) < 1e-9)];
        else
        {
            var top = FindFace(stock, point => Math.Abs(point.Z - 20) < 1e-9);
            selected = scenario == "top-and-side" ? [top, FindFace(stock, point => Math.Abs(point.Y) < 1e-9)] : [top];
        }
        await CheckLocalMoveOrigins(scenario, source, expected, selected, distance, native[scenario][5], native[$"origins-{scenario}"]);
    }
}
