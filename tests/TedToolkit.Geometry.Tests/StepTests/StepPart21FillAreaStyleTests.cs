using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPart21FillAreaStyleTests
{
    /// <summary>Reads the producer's blank name as an empty string and retains the ordered style references and following data.</summary>
    [Test]
    public async Task Should_read_an_unwritten_fill_area_style_name_as_empty_text()
    {
        var explicitName = StepPart21.Parse(Data("#1=FILL_AREA_STYLE('',(#2,#3));"));
        var blankName = StepPart21.Parse(Data("#1=FILL_AREA_STYLE(/* unnamed */, (#2,#3));#2=A();#3=B();#4=C();"));
        var record = blankName.Entities[1];

        await Assert.That(record.Name).IsEqualTo(explicitName.Entities[1].Name);
        await Assert.That(record.Parameters.Length).IsEqualTo(2);
        await Assert.That(record.Parameters[0]).IsEqualTo(new StepParameter.Text(""));
        await Assert.That(StyleIds(record).SequenceEqual(StyleIds(explicitName.Entities[1]))).IsTrue();
        await Assert.That(StyleIds(record).SequenceEqual(new ulong[] { 2, 3 })).IsTrue();
        await Assert.That(blankName.Entities[4].Name).IsEqualTo("C");

        static IEnumerable<ulong> StyleIds(StepEntity entity) =>
            ((StepParameter.List)entity.Parameters[1]).Items.Cast<StepParameter.Reference>().Select(reference => reference.Id);
    }

    /// <summary>Charges the implicit name, the list, and its two references against the ordinary parameter limit.</summary>
    [Test]
    public async Task Should_count_the_implicit_name_against_the_step_parameter_budget()
    {
        var input = Data("#1=FILL_AREA_STYLE(,(#2,#3));#2=A();#3=B();");
        var accepted = StepPart21.Parse(input, new() { MaxParameters = 4 });
        await Assert.That(accepted.Entities.Count).IsEqualTo(3);

        var refused = await Assert.That(() => StepPart21.Parse(input, new() { MaxParameters = 3 })).Throws<StepParseException>();
        await Assert.That(refused?.Error).IsEqualTo(StepParseError.ParameterLimit);
    }

    /// <summary>Limits the compatibility syntax to an omitted fill area name followed by exactly one list.</summary>
    [Test]
    [Arguments("#1=CARTESIAN_POINT(,(0.,0.,0.));")]
    [Arguments("#1=FILL_AREA_STYLE(,);")]
    [Arguments("#1=FILL_AREA_STYLE(,#2);")]
    [Arguments("#1=FILL_AREA_STYLE(,(,#2));")]
    [Arguments("#1=FILL_AREA_STYLE(,(#2),());")]
    [Arguments("#1=FILL_AREA_STYLE_COLOUR(,#2);")]
    public async Task Should_refuse_other_blank_parameter_forms(string record)
    {
        var refused = await Assert.That(() => StepPart21.Parse(Data(record))).Throws<StepParseException>();
        await Assert.That(refused?.Error).IsEqualTo(StepParseError.Syntax);
    }

    private static string Data(string records) => $"ISO-10303-21;DATA;{records}ENDSEC;END-ISO-10303-21;";
}
