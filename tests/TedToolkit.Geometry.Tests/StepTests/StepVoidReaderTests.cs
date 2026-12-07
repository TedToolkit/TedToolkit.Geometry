using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepVoidReaderTests
{
    [Test]
    [Arguments(50, "one", 1, 624, 992)]
    [Arguments(51, "two", 2, 630, 991)]
    public async Task Should_import_closed_cavities_as_distinct_void_regions(int id, string key, int cavityCount,
        int area, int volume)
    {
        var record = Reader(Source()).ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var restored = BrepConverter.ToRecord(body);
        await Assert.That(JsonSerializer.Serialize(restored)).IsEqualTo(json);

        var native = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        var solid = native[key];
        await Assert.That(restored.Vertices.Length).IsEqualTo((int)solid[0]);
        await Assert.That(restored.Edges.Length).IsEqualTo((int)solid[1]);
        await Assert.That(restored.Faces.Length).IsEqualTo((int)solid[2]);
        await Assert.That(restored.Shells.Length).IsEqualTo((int)solid[3]);
        await Assert.That(restored.Regions.Length).IsEqualTo((int)solid[4]);
        await Assert.That(restored.Regions[0].Shells.Single()).IsEqualTo(new ShellUseRecord(0, false));
        await Assert.That(restored.Regions[1].Shells.Length).IsEqualTo(cavityCount + 1);
        for (var i = 0; i < restored.Shells.Length; i++)
        {
            await Assert.That(restored.Regions[1].Shells[i]).IsEqualTo(new ShellUseRecord(i, i == 0));
            if (i == 0)
                continue;
            await Assert.That(restored.Regions[i + 1].IsVoid).IsTrue();
            await Assert.That(restored.Regions[i + 1].Shells.Single()).IsEqualTo(new ShellUseRecord(i, true));
        }
        await Assert.That(body.ClassifyPoint(new(12, 5, 5), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(body.ClassifyPoint(new(8, 5, 5), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(5, 5, 5), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(2));
        if (cavityCount > 1)
            await Assert.That(body.ClassifyPoint(new(1.5, 1.5, 1.5), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(3));

        var measures = BrepOperations.Measure(restored, 1e-7);
        await Assert.That(measures.SolidCount).IsEqualTo(1);
        await Assert.That(measures.VoidCount).IsEqualTo(cavityCount);
        await Assert.That(measures.VoidCount).IsEqualTo((int)solid[5]);
        foreach (var (surfaceArea, netVolume) in new[] { ((double)area, (double)volume), (solid[6], solid[7]) })
        {
            await GeometryAssert.Close(measures.SurfaceArea, surfaceArea, "outer and cavity walls");
            await GeometryAssert.Close(measures.Volume, netVolume, "volume excluding cavities");
        }

        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.005));
        var total = HollowCylinderTests.MeasureMesh(mesh);
        var meshReference = native[$"{key}-mesh"];
        await Assert.That(total.OpenEdges).IsEqualTo((int)meshReference[2]);
        await Assert.That(total.InvalidEdges).IsEqualTo((int)meshReference[3]);
        await Assert.That(total.Euler).IsEqualTo((int)meshReference[4]);
        await GeometryAssert.Close(total.Area, meshReference[5], "welded cavity mesh area");
        await GeometryAssert.Close(total.Volume, meshReference[6], "oriented cavity mesh volume");
    }

    [Test]
    public async Task Should_orient_the_solid_independently_of_all_shell_wrappers()
    {
        var reader = Reader(Source());
        var expected = JsonSerializer.Serialize(reader.ReadSolid(51));
        await Assert.That(JsonSerializer.Serialize(reader.ReadSolid(52))).IsEqualTo(expected);

        var alternate = Source().Replace("#40=ORIENTED_CLOSED_SHELL('',*,#20,.T.);",
            "#40=ORIENTED_CLOSED_SHELL('',*,#20,.F.);", StringComparison.Ordinal)
            .Replace("#41=ORIENTED_CLOSED_SHELL('',*,#30,.F.);",
            "#41=ORIENTED_CLOSED_SHELL('',*,#30,.T.);", StringComparison.Ordinal);
        await Assert.That(JsonSerializer.Serialize(Reader(alternate).ReadSolid(51))).IsEqualTo(expected);

        var shell = reader.ReadShell(42);
        await GeometryAssert.Close(BrepOperations.Measure(shell).Volume, -1000, "standalone oriented shell");
    }

    [Test]
    public async Task Should_reject_an_open_or_repeated_cavity()
    {
        var source = Source();
        var missingFace = source.Replace("#30=CLOSED_SHELL('',(#3037,#3058,#3073,#3085,#3097,#3106));",
            "#30=CLOSED_SHELL('',(#3037,#3058,#3073,#3085,#3097));", StringComparison.Ordinal);
        Action open = () => Reader(missingFace).ReadSolid(51);
        await Assert.That(open).Throws<StepGeometryException>().WithMessageMatching("*#30*missing its opposite use*");
        var repeated = source.Replace("#51=BREP_WITH_VOIDS('Two cavities',#10,(#40,#41));",
            "#51=BREP_WITH_VOIDS('Two cavities',#10,(#40,#40));", StringComparison.Ordinal);
        Action duplicate = () => Reader(repeated).ReadSolid(51);
        await Assert.That(duplicate).Throws<StepGeometryException>().WithMessageMatching("*repeats a face instance*");
    }

    [Test]
    [Arguments(63, "mixed", 3)]
    [Arguments(64, "open", 1)]
    [Arguments(65, "closed", 1)]
    [Arguments(66, "incidence", 1)]
    public async Task Should_group_the_bodies_of_a_shell_based_surface_model(int id, string key, int bodyCount)
    {
        var bodies = Reader(Source()).ReadSurfaceModel((ulong)id);
        var native = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        var samples = native[$"model-{key}"];
        await Assert.That(bodies.Length).IsEqualTo(bodyCount);
        await Assert.That(samples.Length).IsEqualTo(7 * bodyCount);
        for (var i = 0; i < bodies.Length; i++)
        {
            var body = bodies[i];
            var offset = 7 * i;
            body.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That(body.Vertices.Length).IsEqualTo((int)samples[offset]);
            await Assert.That(body.Edges.Length).IsEqualTo((int)samples[offset + 1]);
            await Assert.That(body.Faces.Length).IsEqualTo((int)samples[offset + 2]);
            await Assert.That(body.Shells.Length).IsEqualTo((int)samples[offset + 3]);
            await Assert.That(body.Regions.Length).IsEqualTo((int)samples[offset + 4]);
            var measured = BrepOperations.Measure(body, 1e-7);
            await GeometryAssert.Close(measured.SurfaceArea, samples[offset + 5], $"surface model {key} area");
            await GeometryAssert.Close(measured.Volume, samples[offset + 6], $"surface model {key} volume");
        }
    }

    private static StepGeometryReader Reader(string source) => new(StepPart21.Parse(source));

    private static string Source() => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_voids.stp"));
}
