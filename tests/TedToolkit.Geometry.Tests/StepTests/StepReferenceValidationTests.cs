using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepReferenceValidationTests
{
    [Test]
    [Arguments("missing-product-context", "#1=PRODUCT('p','p','',(#9));")]
    [Arguments("nested-and-repeated", "#18=OUTER((WRAP((#8,#3)),#8),'#77');#3=(A(#18)B(TYPE(#5),#18));")]
    [Arguments("forward-and-self", "#2=FIRST(#18,#2);#18=SECOND(#2);")]
    [Arguments("across-sections", "#1=FIRST(#2);ENDSEC;DATA;#2=SECOND(#1);")]
    [Arguments("first-definition", "#1=A(#8);#1=A(#9);#2=B(#1);")]
    [Arguments("full-width-ids", "#18446744073709551615=A(#18446744073709551614);")]
    public async Task Should_match_pinned_validation_including_nested_occurrences(string name, string data)
    {
        var observations = await SolidCoreReference.ReadObservations("step_reference_validation", "TEDTOOLKIT_STEP_REFERENCE_VALIDATION");
        var native = observations[name];
        var exchange = Parse(data);
        var missing = exchange.FindDanglingReferences();

        await Assert.That(missing.Length).IsEqualTo((int)native[0]);
        for (var i = 0; i < missing.Length; i++)
        {
            var offset = 1 + 4 * i;
            await Assert.That(missing[i]).IsEqualTo(new StepDanglingReference(ReadId(native, offset), ReadId(native, offset + 2)));
        }
        if (name == "first-definition")
            await Assert.That(exchange.DuplicateIds.Single()).IsEqualTo(1UL);
    }

    [Test]
    public async Task Should_honor_cancellation_even_with_no_entities()
    {
        var exchange = Parse("");
        await Assert.That(exchange.FindDanglingReferences().IsEmpty).IsTrue();
        await Assert.That(() => exchange.FindDanglingReferences(new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    private static ulong ReadId(double[] words, int offset) => ((ulong)words[offset] << 32) | (uint)words[offset + 1];

    private static StepExchange Parse(string data) => StepPart21.Parse($"""
        ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;
        DATA;{data}ENDSEC;END-ISO-10303-21;
        """);
}
