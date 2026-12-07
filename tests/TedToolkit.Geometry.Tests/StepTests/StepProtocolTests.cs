using System.Text;
using System.Text.Json;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepProtocolTests
{
    [Test]
    public async Task Should_read_the_same_protocol_and_warning_as_the_pinned_record_reader()
    {
        const string ap242 = "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF";
        var native = await SolidCoreReference.ReadObservations("step_protocol", "TEDTOOLKIT_STEP_PROTOCOL_REFERENCE");
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_protocol_cases.json");
        var cases = JsonSerializer.Deserialize<Dictionary<string, string[]>>(await File.ReadAllTextAsync(path))!;
        cases["last-allowed"] = [.. Enumerable.Repeat("UNKNOWN", 15), "AUTOMOTIVE_DESIGN"];
        cases["over-schema-limit"] = [.. Enumerable.Repeat("UNKNOWN", 16), "AUTOMOTIVE_DESIGN"];
        cases["over-arc-limit"] = [$"{ap242} {{ {string.Concat(Enumerable.Repeat("1 ", 100))} }}"];
        cases["long-unicode"] = [string.Concat(Enumerable.Repeat("é漢🙂", 32)) + "terminal"];
        await Assert.That(cases.Count).IsEqualTo(native.Count);

        foreach (var (name, schemas) in cases)
        {
            var header = new StepHeader { Schemas = [.. schemas] };
            var schemaList = string.Join(", ", schemas.Select(EncodeSchema));
            var exchange = StepPart21.Parse($"""
                ISO-10303-21;HEADER;FILE_SCHEMA(({schemaList}));ENDSEC;
                DATA;#1=CARTESIAN_POINT('origin',(0.,0.,0.));ENDSEC;END-ISO-10303-21;
                """);
            var declared = exchange.Header.GetDeclaredProtocol();
            await Assert.That(declared).IsEqualTo(header.GetDeclaredProtocol()).Because(name);
            var display = Encoding.UTF8.GetBytes(declared.ToString());
            var warning = Encoding.UTF8.GetBytes(declared.Warning ?? "");
            double[] replay = [(int)declared.Protocol, (int?)declared.Edition ?? 0, display.Length,
                .. display.Select(value => (double)value), .. warning.Select(value => (double)value)];
            await Assert.That(replay.SequenceEqual(native[name])).IsTrue().Because(name);
            await Assert.That(exchange.Entities[1].Name).IsEqualTo("CARTESIAN_POINT");
        }
    }

    // STEP's byte escape retains an identifier tab when the string is written.
    private static string EncodeSchema(string schema) => "'" +
        string.Join(@"\X\09", schema.Split('\t').Select(part => StepPart21Writer.FormatString(part)[1..^1])) + "'";
}
