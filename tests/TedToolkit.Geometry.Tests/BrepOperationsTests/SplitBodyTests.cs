using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplitBodyTests
{
    /// <summary>Verifies ordered closed parts, a missed tool, and a tool which stops inside the body.</summary>
    [Test]
    [Arguments("plane")]
    [Arguments("miss")]
    [Arguments("nick")]
    [Arguments("tangent")]
    public async Task Should_match_the_pinned_parts_for_a_bounded_planar_tool(string scenario)
    {
        var input = MakeInput();
        var x = scenario switch { "miss" => 20, "nick" => 5, "tangent" => 0, _ => 3 };
        var plane = (PlanarSurfaceRecord)SurfaceConverter.ToRecord(MakePlane(x));
        var result = BrepOperations.SplitBody(input, plane, new(-1, -1, 11, scenario == "nick" ? 5 : 11));
        var native = (await CurvatureSampleReference.Read())[$"split-body-{scenario}"];
        await CheckParts(result, native);
        if (scenario == "miss" && result is { } miss)
        {
            await Assert.That(ReferenceEquals(input, miss.Negative)).IsTrue();
            await Assert.That(ReferenceEquals(input, miss.Positive)).IsTrue();
        }
        await Assert.That(BrepOperations.Measure(input).Volume).IsEqualTo(1000d).Within(1e-8);
    }

    /// <summary>Verifies a complete axial cut through a hollow cylinder preserves its bore and the cap loops.</summary>
    [Test]
    public async Task Should_keep_the_bore_in_both_parts_of_an_axial_cut()
    {
        var hollow = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 5, 1.5, 3, 0, 360);
        var input = BrepConverter.ToRecordWithRadialUses(hollow);
        var tool = (PlanarSurfaceRecord)SurfaceConverter.ToRecord(new PlanarSurface3d(new(0, 0, 2), new(1, 0, 0), new(0, 1, 0)));
        var result = BrepOperations.SplitBody(input, tool, new(-5, -5, 5, 5));
        await CheckParts(result, (await CurvatureSampleReference.Read())["split-body-annulus"]);
        var parts = result!.Value;
        var lower = BrepConverter.ToKernel(parts.Negative);
        var upper = BrepConverter.ToKernel(parts.Positive);
        await Assert.That(lower.GetRegion(lower.ClassifyPoint(new(0, 0, 1)).Region!.Value).IsExterior).IsTrue();
        await Assert.That(upper.GetRegion(upper.ClassifyPoint(new(0, 0, 3)).Region!.Value).IsExterior).IsTrue();
    }

    internal static BrepRecord MakeInput() => BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));

    internal static PlanarSurface3d MakePlane(double x, bool reversed = false) => reversed
        ? new(new(x, 0, 0), new(0, 0, 1), new(0, 1, 0))
        : new(new(x, 0, 0), new(0, 1, 0), new(0, 0, 1));

    internal static async Task CheckParts((BrepRecord Negative, BrepRecord Positive)? result, double[] native)
    {
        await Assert.That(result.HasValue).IsEqualTo(native[0] > 0);
        if (result is not { } pair)
            return;
        var values = new List<double> { 1 };
        foreach (var record in new[] { pair.Negative, pair.Positive })
        {
            var solid = BrepConverter.ToKernel(record, validateTopology: true);
            values.AddRange([solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length, solid.GetVolume(relativeTolerance: 1e-10)]);
            await Assert.That(solid.IsManifoldSolid).IsTrue();
            var report = solid.CheckBrep(BrepValidationLevel.Full);
            if (!report.IsValid)
                throw new InvalidOperationException($"Invalid sliced solid. {string.Join(", ", report.Findings)}.");
        }
        await SurfaceControlNetEditTests.CheckValues(values.ToArray(), native, 1e-8);
    }
}
