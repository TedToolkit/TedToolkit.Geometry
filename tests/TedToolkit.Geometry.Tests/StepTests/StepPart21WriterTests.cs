using System.Globalization;
using System.Text;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPart21WriterTests
{
    // Adapts numbers_and_strings and string_writes_characters_outside_the_bmp_as_x4 in SolidCore.
    [Test]
    public async Task Should_encode_reals_and_unicode_literals_like_the_pinned_writer()
    {
        var reference = await ReadRust();
        double[] numbers = [1, 1e-6, -2.5e20, 3e100, -0d, double.Epsilon, double.MaxValue, double.NegativeInfinity, double.NaN];
        string[] words = ["it's", "é", "\uFFFF", "\U00010000", "🚀", "\U0010FFFF", "é🚀中", "a'b\\🚀\n\u007F"];
        var culture = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("fr-FR");
            await Assert.That(string.Join('|', numbers.Select(StepPart21Writer.FormatReal))).IsEqualTo(Text(reference["writer-reals"]));
            await Assert.That(string.Join('|', words.Select(StepPart21Writer.FormatString))).IsEqualTo(Text(reference["writer-strings"]));
        }
        finally
        {
            CultureInfo.CurrentCulture = culture;
        }

        var writer = new StepPart21Writer();
        writer.AddShared("EXAMPLE", words.Select(word => (StepParameter)new StepParameter.Text(word)).ToArray());
        var parameters = StepPart21.Parse(writer.WriteFile("words.stp", "AUTOMOTIVE_DESIGN")).Entities[1].Parameters;
        var decoded = parameters.Cast<StepParameter.Text>().Select(parameter => parameter.Value);
        await Assert.That(decoded.SequenceEqual(words[..^1].Append("a'b\\🚀\n"))).IsTrue();
    }

    // SolidCore string_into preserves tab, LF, and CR as individual X2 escapes (f35c421).
    [Test]
    public async Task Should_preserve_only_tab_line_feed_and_carriage_return_among_ascii_control_characters()
    {
        var controls = new string(Enumerable.Range(0, 32).Select(value => (char)value).Append('\u007F').ToArray());
        const string expected = @"'\X2\0009\X0\\X2\000A\X0\\X2\000D\X0\'";
        await Assert.That(StepPart21Writer.FormatString(controls)).IsEqualTo(expected);

        var writer = new StepPart21Writer();
        var id = writer.AddShared("EXAMPLE", new StepParameter.Text(controls));
        var shared = writer.AddShared("EXAMPLE", new StepParameter.Text("\t\n\r"));
        var empty = writer.AddShared("EXAMPLE", new StepParameter.Text(""));
        await Assert.That(shared).IsEqualTo(id);
        await Assert.That(empty).IsNotEqualTo(id);

        var parsed = StepPart21.Parse(writer.WriteFile("control\t\r\n\u007F.stp", "AUTOMOTIVE_DESIGN"));
        await Assert.That(parsed.Header.FileName).IsEqualTo("control\t\r\n.stp");
        await Assert.That(parsed.Entities[id].Parameters[0]).IsEqualTo(new StepParameter.Text("\t\n\r"));
        await Assert.That(parsed.Entities[empty].Parameters[0]).IsEqualTo(new StepParameter.Text(""));
    }

    [Test]
    public async Task Should_share_geometry_and_emit_distinct_instances_with_stable_ids()
    {
        var writer = new StepPart21Writer();
        StepParameter[] vertex = [new StepParameter.Text(""), new StepParameter.Reference(4)];
        var distinct = writer.AddDistinct("VERTEX_POINT", vertex);
        var shared = writer.AddShared("VERTEX_POINT", vertex);
        var repeated = writer.AddShared("VERTEX_POINT", vertex);
        StepRecord[] parts = [new("SI_UNIT", [new StepParameter.Enumeration("MILLI"), new StepParameter.Enumeration("METRE")]),
            new("NAMED_UNIT", [new StepParameter.Derived()]), new("LENGTH_UNIT", [])];
        var unit = writer.AddComplex(parts);
        Array.Reverse(parts);
        var sameUnit = writer.AddComplex(parts);
        var point = writer.AddShared("CARTESIAN_POINT", new StepParameter.Text("a'b\\é🚀中"),
            new StepParameter.List([new StepParameter.Real(1), new StepParameter.Real(1e-6), new StepParameter.Real(-2.5e20)]));
        StepParameter[] values = [new StepParameter.Integer(long.MinValue), new StepParameter.Reference(ulong.MaxValue),
            new StepParameter.Binary("0F"), new StepParameter.Omitted(), new StepParameter.Typed("LENGTH_MEASURE", [new StepParameter.List([
                new StepParameter.Real(double.NaN), new StepParameter.Real(double.PositiveInfinity), new StepParameter.Real(double.NegativeInfinity),
            ])])];
        var example = writer.AddShared("EXAMPLE", values);
        var sameExample = writer.AddShared("EXAMPLE", values);
        var file = writer.WriteFile("é🚀.stp", "AUTOMOTIVE_DESIGN");
        var read = StepPart21.Parse(file);
        var reference = await ReadRust();
        double[] actual = [distinct, shared, repeated, unit, sameUnit, point, example, sameExample, writer.Count, writer.NonFiniteRealCount,
            read.Entities.Count];
        await Assert.That(actual.SequenceEqual(reference["writer-instances"])).IsTrue();
        await Assert.That(actual.SequenceEqual(new double[] { 1, 2, 2, 3, 3, 4, 5, 5, 5, 6, 5 })).IsTrue();
        await Assert.That(file).IsEqualTo(Text(reference["writer-file"]));
        await Assert.That(file.Contains(writer.WriteData(), StringComparison.Ordinal)).IsTrue();
        await Assert.That(read.DuplicateIds.IsEmpty).IsTrue();
        await Assert.That(read.Entities[1].Parameters[1]).IsEqualTo(new StepParameter.Reference(4));
        await Assert.That(read.Entities[2].Parameters[1]).IsEqualTo(new StepParameter.Reference(4));
        await Assert.That(read.Entities[3].Records.Select(component => component.Name)
            .SequenceEqual(new[] { "LENGTH_UNIT", "NAMED_UNIT", "SI_UNIT" })).IsTrue();
        var readValues = read.Entities[example].Parameters;
        await Assert.That(readValues[0]).IsEqualTo(new StepParameter.Integer(long.MinValue));
        await Assert.That(readValues[1]).IsEqualTo(new StepParameter.Reference(ulong.MaxValue));
        await Assert.That(readValues[2]).IsEqualTo(new StepParameter.Binary("0F"));
        await Assert.That(readValues[3]).IsTypeOf<StepParameter.Omitted>();
        var nested = (StepParameter.List)((StepParameter.Typed)readValues[4]).Arguments.Single();
        await Assert.That(nested.Items.All(parameter => parameter is StepParameter.Real { Value: 0 })).IsTrue();
    }

    [Test]
    public async Task Should_round_trip_a_custom_header_and_the_bit_patterns_of_finite_reals()
    {
        var header = new StepHeader
        {
            FileName = "装配 🚀.stp", Timestamp = "2026-11-23T04:05:06Z", Descriptions = ["A's part", "Part \\ B"],
            ImplementationLevel = "2;1", Authors = ["Ada", "Léa"], Organizations = ["Engineering"],
            PreprocessorVersion = "TedToolkit.Geometry", OriginatingSystem = "Geometry", Authorization = "example",
            Schemas = ["AUTOMOTIVE_DESIGN", "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"],
        };
        var values = new List<double> { 0, -0d, double.Epsilon, -double.Epsilon, double.MaxValue, double.MinValue, 1e16, 1.01e-308 };
        var random = new Random(91);
        var bytes = new byte[8];
        for (var i = 0; i < 256; i++)
        {
            random.NextBytes(bytes);
            var sample = BitConverter.ToDouble(bytes);
            if (double.IsFinite(sample))
                values.Add(sample);
        }

        var writer = new StepPart21Writer();
        writer.AddShared("NUMBERS", values.Select(value => (StepParameter)new StepParameter.Real(value)).ToArray());
        var parsed = StepPart21.Parse(writer.WriteFile(header));
        var roundTrip = parsed.Header;
        await Assert.That(roundTrip.Descriptions.SequenceEqual(header.Descriptions)).IsTrue();
        await Assert.That(roundTrip.Authors.SequenceEqual(header.Authors)).IsTrue();
        await Assert.That(roundTrip.Organizations.SequenceEqual(header.Organizations)).IsTrue();
        await Assert.That(roundTrip.Schemas.SequenceEqual(header.Schemas)).IsTrue();
        await Assert.That(roundTrip with { Descriptions = header.Descriptions, Authors = header.Authors,
            Organizations = header.Organizations, Schemas = header.Schemas }).IsEqualTo(header);
        var originals = values.Select(BitConverter.DoubleToInt64Bits);
        var decoded = parsed.Entities[1].Parameters.Cast<StepParameter.Real>().Select(real => BitConverter.DoubleToInt64Bits(real.Value));
        await Assert.That(decoded.SequenceEqual(originals)).IsTrue();
        await Assert.That(writer.NonFiniteRealCount).IsEqualTo(0L);
    }

    [Test]
    public async Task Should_leave_instance_numbering_and_diagnostics_unchanged_after_an_invalid_addition()
    {
        var writer = new StepPart21Writer();
        StepParameter nested = new StepParameter.Integer(4);
        for (var i = 0; i < 64; i++)
            nested = new StepParameter.List([nested]);
        var tooMany = Enumerable.Range(0, 65).Select(i => new StepRecord($"A{i}", [])).ToArray();
        Action invalid = () => writer.AddShared("EXAMPLE", new StepParameter.Real(double.NaN), new StepParameter.Binary("0F\""));
        Action invalidKeyword = () => writer.AddShared("INVALID NAME");
        Action deep = () => writer.AddDistinct("EXAMPLE", nested);
        Action complex = () => writer.AddComplex(tooMany);
        await Assert.That(invalid).Throws<ArgumentException>();
        await Assert.That(invalidKeyword).Throws<ArgumentException>();
        await Assert.That(deep).Throws<ArgumentException>();
        await Assert.That(complex).Throws<ArgumentException>();
        await Assert.That(writer.Count).IsEqualTo(0);
        await Assert.That(writer.NonFiniteRealCount).IsEqualTo(0L);
        await Assert.That(writer.WriteData()).IsEqualTo("");
        await Assert.That(writer.AddComplex(tooMany.AsSpan(0, 64))).IsEqualTo(1UL);
        await Assert.That(StepPart21.Parse(writer.WriteFile("limit.stp", "AUTOMOTIVE_DESIGN")).Entities[1].Records.Length).IsEqualTo(64);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_exchange", "TEDTOOLKIT_STEP_EXCHANGE_SOLIDCORE_REFERENCE");

    private static string Text(double[] bytes) => Encoding.ASCII.GetString(Array.ConvertAll(bytes, value => checked((byte)value)));
}
