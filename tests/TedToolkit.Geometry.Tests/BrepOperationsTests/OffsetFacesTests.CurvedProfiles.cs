using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    /// <summary>Checks exact stepped profiles and counts rails shared by neighboring walls.</summary>
    [Test]
    [Arguments("d-up", 2d, 1, 2, 2)]
    [Arguments("d-down", -2d, 1, 2, 2)]
    [Arguments("d-surround", -2d, 1, 2, 2)]
    [Arguments("ellipse-up", 2d, 1, 1, 0)]
    [Arguments("ellipse-down", -2d, 1, 1, 0)]
    [Arguments("mixed-profile-up", 1.5d, 2, 3, 2)]
    public async Task Should_close_the_native_steps_for_curved_profiles(string scenario, double distance,
        int selectedCount, int railCount, int sharedRailCount)
    {
        var (record, native) = await SolidCoreReference.ReadRecord("curved_profile_face_steps",
            "TEDTOOLKIT_CURVED_PROFILE_FACE_STEPS_REFERENCE", $"{scenario}-stock");
        var stock = BrepConverter.ToKernel(SolidCoreBrepReference.Read(record));
        var selection = SelectProfileStep(stock, selectSurrounding: scenario == "d-surround");
        await Assert.That(selection.Length).IsEqualTo(selectedCount);
        await Assert.That(native[scenario][0]).IsEqualTo(1d);
        var moved = await Compare(stock, selection, distance, native[scenario], native[$"history-{scenario}"]);
        var rails = 0;
        var shared = 0;
        var lower = Math.Min(20, 20 + distance);
        var upper = Math.Max(20, 20 + distance);
        for (var i = 0; i < moved.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = moved.GetEdge(id);
            var a = moved.GetVertex(edge.StartVertex!.Value).Point;
            var b = moved.GetVertex(edge.EndVertex!.Value).Point;
            if (Math.Abs(a.X - b.X) > 1e-9 || Math.Abs(a.Y - b.Y) > 1e-9 ||
                Math.Abs(Math.Min(a.Z, b.Z) - lower) > 1e-9 || Math.Abs(Math.Max(a.Z, b.Z) - upper) > 1e-9)
                continue;
            rails++;
            var uses = moved.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            if (uses[0].Face != uses[1].Face)
                shared++;
        }
        await Assert.That(rails).IsEqualTo(railCount);
        await Assert.That(shared).IsEqualTo(sharedRailCount);

        if (scenario.StartsWith("ellipse", StringComparison.Ordinal) || scenario == "mixed-profile-up")
        {
            var (cx, cy) = scenario == "mixed-profile-up" ? (31d, 19d) : (12d, 12d);
            var rims = moved.Edges.ToArray().Where(edge => edge.StartVertex == edge.EndVertex).ToArray();
            await Assert.That(rims.Length).IsEqualTo(2);
            foreach (var edge in rims)
                foreach (var fraction in new[] { .09, .31, .62, .83 })
                {
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                    var x = (point.X - cx) / 5;
                    var y = (point.Y - cy) / 3;
                    await Assert.That(x * x + y * y).IsEqualTo(1d).Within(1e-10);
                }
        }
    }
}
