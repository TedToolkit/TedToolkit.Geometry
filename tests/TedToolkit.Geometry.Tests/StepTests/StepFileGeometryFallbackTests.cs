using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFileGeometryFallbackTests
{
    [Test]
    [Arguments("shared")]
    [Arguments("recovered")]
    [Arguments("source-fallback")]
    public async Task File_mapping_matches_successful_body_choice_failures_and_parameter_index(string scenario)
    {
        var mapped = ReadFile(scenario);
        var native = await SolidCoreReference.ReadObservations("step_file_import", "TEDTOOLKIT_STEP_FILE_IMPORT_REFERENCE");
        var index = mapped.ParameterCurves;
        var prefix = $"mapping-{scenario}-";
        await Compare(mapped.Bodies.SelectMany(body => new[] { (double)body.Topology.Id, body.Units.MillimetersPerLengthUnit }).ToArray(),
            native[prefix + "bodies"], "successful bodies and effective units");
        await Compare(mapped.Failures.Select(failure => (double)failure.Id).ToArray(), native[prefix + "failures"], "failures in discovery order");
        await Compare(index.FaceSurfaces.SelectMany(pair => new[] { (double)pair.Key, pair.Value }).ToArray(),
            native[prefix + "faces"], "surviving face charts");
        await Compare(index.ByEdge.SelectMany(pair => new[] { (double)pair.Key, pair.Value.Length }).ToArray(),
            native[prefix + "edges"], "surviving edge associations");
        await Compare(index.Diagnostics.Select(item => (double)item.EntityId!.Value).ToArray(),
            native[prefix + "diagnostics"], "surviving parameter-curve diagnostics");
        var line = (StepFileUvCurve.Line)index.ByEdge[15][0].Curve;
        await Compare([line.Origin.X, line.Origin.Y, line.Direction.X, line.Direction.Y], native[prefix + "shared-line"],
            "shared edge in the first successful body's units");

        if (scenario == "shared")
        {
            await Assert.That(mapped.Source.ParameterCurves.ByEdge.ContainsKey(86)).IsTrue();
            await Assert.That(index.ByEdge.ContainsKey(86)).IsFalse();
            var authoredLine = (StepFileUvCurve.Line)mapped.Source.ParameterCurves.ByEdge[15][0].Curve;
            await Assert.That(authoredLine.Direction.Y).IsGreaterThan(line.Direction.Y);
            await Assert.That(mapped.Failures.Select(failure => failure.Id).SequenceEqual(new ulong[] { 80, 83, 39 })).IsTrue();
        }
        else
        {
            await Assert.That(mapped.Bodies.All(body => body.Topology.Shells.Single().Id is null)).IsTrue();
            await Assert.That(mapped.Bodies[0].Vertices[11]).IsEqualTo(new Point3d(25, 0, 0));
            await Assert.That(mapped.Bodies[1].Vertices[11]).IsEqualTo(new Point3d(2.5, 0, 0));
            await Assert.That(mapped.Failures.Any(failure => failure.Id == 42)).IsFalse();
        }
    }

    private static StepMappedFile ReadFile(string scenario)
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        var template = File.ReadAllText(Path.Combine(directory, "step_file_units_curves.stp")).ReplaceLineEndings("\n")
            .Replace("/*PRIMARY_CONTEXT*/", "GLOBAL_UNIT_ASSIGNED_CONTEXT((#112,#115))", StringComparison.Ordinal)
            .Replace("/*SECONDARY_CONTEXT*/", "GLOBAL_UNIT_ASSIGNED_CONTEXT((#110,#111))", StringComparison.Ordinal);
        var source = scenario switch
        {
            "shared" => template.Replace("'Primary chart',(#41)", "'Primary chart',(#43)", StringComparison.Ordinal),
            "recovered" => template.Replace("(#41));", "(#43));", StringComparison.Ordinal),
            _ => template.Replace("(#41));", "(#99998));", StringComparison.Ordinal),
        };
        var addendum = File.ReadAllText(Path.Combine(directory, "step_file_geometry_fallback_addendum.txt"))
            .Replace("/*LOOSE_FACE*/", scenario == "source-fallback" ? "" : "#39=ADVANCED_FACE('',(),#84,.T.);", StringComparison.Ordinal);
        return StepGeometryReader.ReadFileGeometry(StepPart21.Parse(source.Replace("ENDSEC;\nEND-ISO-10303-21;",
            addendum + "ENDSEC;\nEND-ISO-10303-21;", StringComparison.Ordinal)));
    }

    private static async Task Compare(IReadOnlyList<double> actual, IReadOnlyList<double> expected, string subject)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Count).Because(subject);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-14 * Math.Max(Math.Abs(expected[i]), 1))
                .Because($"{subject}, value {i}");
    }
}
