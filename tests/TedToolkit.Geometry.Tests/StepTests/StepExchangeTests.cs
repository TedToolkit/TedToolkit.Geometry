using System.Text;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepExchangeTests
{
    [Test]
    public async Task Should_parse_simple_and_complex_records_with_their_parameter_kinds()
    {
        const string text = """
            ISO-10303-21;
            HEADER;FILE_DESCRIPTION((''),'2;1');
            FILE_NAME('a','',(''),(''),'','sys','');
            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
            DATA;
            #1=CARTESIAN_POINT('p',(0.,1.5E1,-2));
            /* c */ #2=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
            #3=X('it''s','\X2\00E9\X0\',$,#1,LENGTH_MEASURE(1.E-3),"0F");
            ENDSEC;
            END-ISO-10303-21;
            """;
        var rust = (await ReadRust())["simple"];
        var parsed = StepPart21.Parse(text);
        await Assert.That(parsed.Header.FileName).IsEqualTo("a");
        await Assert.That(parsed.Header.OriginatingSystem).IsEqualTo("sys");
        await Assert.That(parsed.Header.ImplementationLevel).IsEqualTo("2;1");
        await Assert.That(parsed.Header.Schemas.Single()).IsEqualTo("AUTOMOTIVE_DESIGN");
        await Assert.That(parsed.Entities[1].Name).IsEqualTo("CARTESIAN_POINT");
        var xyz = (StepParameter.List)parsed.Entities[1].Parameters[1];
        await Assert.That(xyz.Items[2]).IsTypeOf<StepParameter.Integer>();
        await Assert.That(parsed.Entities[2].FindRecord("SI_UNIT")!.Parameters[0]).IsEqualTo(new StepParameter.Enumeration("MILLI"));
        await Assert.That(parsed.Entities[2].FindRecord("NAMED_UNIT")!.Parameters[0]).IsTypeOf<StepParameter.Derived>();
        var x = parsed.Entities[3].Parameters;
        await Assert.That(x[0]).IsEqualTo(new StepParameter.Text("it's"));
        await Assert.That(x[1]).IsEqualTo(new StepParameter.Text("é"));
        await Assert.That(x[2]).IsTypeOf<StepParameter.Omitted>();
        await Assert.That(x[3]).IsEqualTo(new StepParameter.Reference(1));
        await Assert.That(x[5]).IsEqualTo(new StepParameter.Binary("0F"));
        var actual = new double[] { parsed.Entities.Count, parsed.Header.Schemas.Length, parsed.Header.OriginatingSystem.Length,
            parsed.Entities[2].Records.Length, x[4].AsNumber()!.Value, xyz.Items[0].AsNumber()!.Value,
            xyz.Items[1].AsNumber()!.Value, xyz.Items[2].AsNumber()!.Value, ((StepParameter.Text)x[1]).Value[0] };
        await Assert.That(actual.SequenceEqual(rust)).IsTrue();
    }

    [Test]
    public async Task Should_resume_at_the_next_header_keyword_and_keep_data_available()
    {
        var rust = (await ReadRust())["headers"];
        var parsed = StepPart21.Parse("""
            ISO-10303-21;
            HEADER;
            FILE_DESCRIPTION((''), '2;1');1');

            FILE_NAME('','',(''),(''),'','sys','');

            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
            ENDSEC;
            DATA;
            #1=A();
            ENDSEC;
            END-ISO-10303-21;
            """);
        await Assert.That(parsed.Entities[1].Name).IsEqualTo("A");
        await Assert.That(parsed.Entities.Count).IsEqualTo((int)rust[0]);
        await Assert.That(parsed.Header.Schemas.Length).IsEqualTo((int)rust[1]);
        await Assert.That(parsed.Header.OriginatingSystem.Length).IsEqualTo((int)rust[2]);
        var line = ParseError("ISO-10303-21;\nHEADER;\nFILE_NAME('a');junk').;ENDSEC;DATA;ENDSEC;END-ISO-10303-21;");
        await Assert.That(line.Error).IsEqualTo(StepParseError.Syntax);
    }

    [Test]
    public async Task Should_report_the_data_line_when_the_header_end_is_missing()
    {
        var rust = (await ReadRust())["headers"];
        foreach (var section in new[] { "DATA;", "DATA('d',('AUTOMOTIVE_DESIGN'));" })
        {
            var error = ParseError($"ISO-10303-21;\nHEADER;\nBAD;\n{section}\n#1=A();\nENDSEC;\nEND-ISO-10303-21;");
            await Assert.That(error.Error).IsEqualTo(StepParseError.Syntax);
            await Assert.That(error.Line).IsEqualTo((int)rust[3]);
        }
    }

    [Test]
    public async Task Should_resume_after_many_damaged_header_records_and_report_the_failing_line()
    {
        const int count = 100_000;
        var bad = string.Concat(Enumerable.Repeat("BAD;\n", count));
        var prefix = $"ISO-10303-21;\nHEADER;\n{bad}";
        const string data = "DATA;\n#1=A();\nENDSEC;\nEND-ISO-10303-21;";
        var parsed = StepPart21.Parse(prefix + "ENDSEC;\n" + data);
        await Assert.That(parsed.Entities[1].Name).IsEqualTo("A");
        var error = ParseError(prefix + data);
        var rust = (await ReadRust())["headers"];
        await Assert.That(error.Line).IsEqualTo(count + 3);
        await Assert.That(error.Line).IsEqualTo((int)rust[4]);
    }

    [Test]
    public async Task Should_expand_short_names_and_order_instances_across_data_sections()
    {
        const string text = """
            ISO-10303-21;
            DATA('first',('AUTOMOTIVE_DESIGN'));
            #5=FCBND('',#2,.t.);
            #3=SOME_SHRT('');
            #4=VRTPNT('',#1);
            ENDSEC;
            DATA;
            #2=PLYLP('',(#1));
            #1=CRTPNT('',(0.,1.,2.));
            #3=OTHER();
            ENDSEC;
            END-ISO-10303-21;
            """;
        var parsed = StepPart21.Parse(text);
        string[] expected = ["CARTESIAN_POINT", "POLY_LOOP", "SOME_SHRT", "VERTEX_POINT", "FACE_BOUND"];
        var rust = (await ReadRust())["short-names"];
        await Assert.That(rust.All(value => value == 1)).IsTrue();
        await Assert.That(parsed.Entities.Values.Select(entity => entity.Name).SequenceEqual(expected)).IsTrue();
        await Assert.That(parsed.Entities.Keys.SequenceEqual(new ulong[] { 1, 2, 3, 4, 5 })).IsTrue();
        await Assert.That(parsed.DuplicateIds.Single()).IsEqualTo(3UL);
        await Assert.That(parsed.Entities[5].Parameters[2].AsBoolean()).IsTrue();
    }

    [Test]
    public async Task Should_report_invalid_literals_nesting_and_exchange_markers()
    {
        string[] invalid = ["#=A();", "#99999999999999999999999=A();", "#1=A(1e999999.);",
            "#1=A(.);", "#1=A(+.);", "#1=A(-.E3);", "#1=A(99999999999999999999);"];
        var rust = (await ReadRust())["validation"];
        await Assert.That(invalid.Length).IsEqualTo((int)rust[0]);
        foreach (var data in invalid)
            await Assert.That(ParseError(Data(data)).Error).IsEqualTo(StepParseError.Syntax).Because(data);
        await Assert.That(ParseError("").Error).IsEqualTo(StepParseError.InvalidSignature);
        await Assert.That(ParseError("garbage").Error).IsEqualTo(StepParseError.InvalidSignature);
        await Assert.That(ParseError("ISO-10303-21;").Error).IsEqualTo(StepParseError.MissingEnd);
        foreach (var partial in new[] { "#1=A(", "#1=A('x", "#1=A(/*" })
            await Assert.That(ParseError("ISO-10303-21;DATA;" + partial).Error).IsEqualTo(StepParseError.Syntax);
        var deep = Data("#1=A(" + new string('(', 10_000) + new string(')', 10_000) + ");");
        await Assert.That(ParseError(deep).Error).IsEqualTo(StepParseError.Syntax);
        var parts = string.Concat(Enumerable.Repeat("A()", 64));
        await Assert.That(StepPart21.Parse(Data($"#1=({parts});")).Entities[1].Records.Length).IsEqualTo(64);
        await Assert.That(ParseError(Data($"#1=({parts}A());")).Error).IsEqualTo(StepParseError.Syntax);

        var allowed = StepPart21.Parse("\uFEFF" + Data("#1=A(1.E999999);#1=B();"));
        await Assert.That(allowed.DuplicateIds.Length).IsEqualTo((int)rust[1]);
        await Assert.That(allowed.Entities.Count).IsEqualTo((int)rust[2]);
        var value = (StepParameter.Real)allowed.Entities[1].Parameters[0];
        await Assert.That(double.IsPositiveInfinity(value.Value)).IsTrue();
        await Assert.That(value.AsNumber()).IsNull();
        await Assert.That(rust[3]).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_decode_step_strings_and_scan_unterminated_escape_runs_once()
    {
        var escapes = StepPart21.Parse(Data(
            """#1=A('\X\E9','a\X2\00E900E8\X0\b','\X2\5706\X0\\X2\89D2\X0\20','\X4\0001F600\X0\\X2\00E9\X0\\S\a','\S\é');"""));
        var values = escapes.Entities[1].Parameters.OfType<StepParameter.Text>().Select(parameter => parameter.Value).ToArray();
        string[] expected = ["é", "aéèb", "圆角20", "😀éá", @"\S\é"];
        await Assert.That(values.SequenceEqual(expected)).IsTrue();
        var rust = (await ReadRust())["unicode"];
        await Assert.That(values.Select(value => (double)value.EnumerateRunes().Count()).SequenceEqual(rust)).IsTrue();

        foreach (var tag in new[] { @"\X2\ ", @"\X4\ " })
        {
            var raw = string.Concat(Enumerable.Repeat(tag, 100_000));
            var decoded = (StepParameter.Text)StepPart21.Parse(Data($"#1=A('{raw}');")).Entities[1].Parameters[0];
            await Assert.That(decoded.Value).IsEqualTo(raw);
        }
        var closed = string.Concat(Enumerable.Repeat(@"\X2\00E9\X0\", 100_000));
        var repeated = (StepParameter.Text)StepPart21.Parse(Data($"#1=A('{closed}');")).Entities[1].Parameters[0];
        await Assert.That(repeated.Value).IsEqualTo(new string('é', 100_000));
    }

    /// <summary>Reads the original names from the pinned producer example alongside standard STEP escapes.</summary>
    [Test]
    public async Task Should_retain_undoubled_apostrophes_in_header_and_data_strings()
    {
        const string exchange = """
            ISO-10303-21;HEADER;
            FILE_NAME('Brut d'usinage.STEP','',(''),(''),'','','');
            ENDSEC;DATA;
            #1=PRODUCT('Brut d'usinage','l' atelier','',(#3));
            #2=A('d''usinage','it''s' , 'x' /* c */ ,'q''');
            #3=B('a'b'c' );
            #4=DOCUMENT_FILE('D\X2\00e9\X0\faut_Brut d'usinage_.STEP','',$);
            ENDSEC;END-ISO-10303-21;
            """;
        var parsed = StepPart21.Parse(exchange);

        await Assert.That(parsed.Header.FileName).IsEqualTo("Brut d'usinage.STEP");
        await Assert.That(Text(1).SequenceEqual(new[] { "Brut d'usinage", "l' atelier", "" })).IsTrue();
        await Assert.That(Text(2).SequenceEqual(new[] { "d'usinage", "it's", "x", "q'" })).IsTrue();
        await Assert.That(Text(3).Single()).IsEqualTo("a'b'c");
        await Assert.That(Text(4).SequenceEqual(new[] { "Défaut_Brut d'usinage_.STEP", "" })).IsTrue();
        await Assert.That(parsed.Entities[4].Parameters.Length).IsEqualTo(3);

        IEnumerable<string> Text(ulong id) => parsed.Entities[id].Parameters.OfType<StepParameter.Text>().Select(value => value.Value);
    }

    /// <summary>Preserves comment-shaped text within a label and still refuses unterminated strings and comments.</summary>
    [Test]
    public async Task Should_distinguish_apostrophe_lookahead_from_the_text_it_inspects()
    {
        var label = "title' " + string.Concat(Enumerable.Repeat("/* not' a nested' /* text */ ", 2000)) + "end";
        var parsed = StepPart21.Parse(Data($"#1=A('{label}');"));
        await Assert.That(((StepParameter.Text)parsed.Entities[1].Parameters[0]).Value).IsEqualTo(label);

        await Assert.That(ParseError(Data("#1=A('Brut d'usinage);")).Message).Contains("Unterminated string");
        await Assert.That(ParseError(Data("#1=A('text' /* open comment );")).Message).Contains("Unterminated comment");
    }

    [Test]
    public async Task Should_enforce_utf8_entity_record_and_parameter_budgets()
    {
        var nested = Data("#1=A($,($),T(1.));");
        var two = Data("#1=A($,$);#2=A($,$);");
        await Assert.That(StepPart21.Parse(nested, new() { MaxParameters = 5 }).Entities.Count).IsEqualTo(1);
        await Assert.That(ParseError(nested, new() { MaxParameters = 4 }).Error).IsEqualTo(StepParseError.ParameterLimit);
        await Assert.That(ParseError(two, new() { MaxParameters = 3 }).Error).IsEqualTo(StepParseError.ParameterLimit);
        await Assert.That(ParseError("ISO-10303-21;HEADER;FILE_NAME('t');ENDSEC;DATA;#1=A($);ENDSEC;END-ISO-10303-21;",
            new() { MaxParameters = 1 }).Error).IsEqualTo(StepParseError.ParameterLimit);

        var complex = Data("#1=(A()B()C());");
        await Assert.That(StepPart21.Parse(complex, new() { MaxRecords = 3 }).Entities[1].Records.Length).IsEqualTo(3);
        await Assert.That(ParseError(complex, new() { MaxRecords = 2 }).Error).IsEqualTo(StepParseError.RecordLimit);
        await Assert.That(ParseError(Data("#1=(A()B());#2=C();"), new() { MaxRecords = 2 }).Error).IsEqualTo(StepParseError.RecordLimit);
        await Assert.That(StepPart21.Parse(two, new() { MaxEntities = 2 }).Entities.Count).IsEqualTo(2);
        await Assert.That(ParseError(Data("#1=A();#1=A();#1=A();"), new() { MaxEntities = 2 }).Error).IsEqualTo(StepParseError.EntityLimit);

        var unicode = "\uFEFF" + Data("#1=A('é円🚀');");
        var bytes = Encoding.UTF8.GetByteCount(unicode);
        await Assert.That(ParseError(unicode, new() { MaxUtf8Bytes = bytes - 1 }).Error).IsEqualTo(StepParseError.TextLimit);
        await Assert.That(StepPart21.Parse(unicode, new() { MaxUtf8Bytes = bytes }).Entities.Count).IsEqualTo(1);
        await Assert.That(StepPart21.Parse(unicode, new() { MaxUtf8Bytes = 1024 << 20 }).Entities.Count).IsEqualTo(1);
        const string largePrefix = "ISO-10303-21;DATA;#1=A('";
        var splitPair = largePrefix + new string('x', 65535 - largePrefix.Length) + "🚀');ENDSEC;END-ISO-10303-21;";
        var splitBytes = Encoding.UTF8.GetByteCount(splitPair);
        await Assert.That(StepPart21.Parse(splitPair, new() { MaxUtf8Bytes = splitBytes }).Entities.Count).IsEqualTo(1);
        await Assert.That(ParseError(splitPair, new() { MaxUtf8Bytes = splitBytes - 1 }).Error).IsEqualTo(StepParseError.TextLimit);
    }

    [Test]
    public async Task Should_report_progress_cancel_and_skip_edition_three_sections()
    {
        const string exchange = """
            ISO-10303-21;
            ANCHOR; <name> = 'ENDSEC;'; ENDSEC;
            REFERENCE; /* ENDSEC; */ #3 = <reference/ENDSEC;>; ENDSEC;
            DATA; #1=A(1); ENDSEC;
            SIGNATURE; "ENDSEC;"; ENDSEC;
            END-ISO-10303-21;
            """;
        var seen = new List<StepReadProgress>();
        var parsed = StepPart21.Parse(exchange, progress: new ReadObserver(seen.Add));
        await Assert.That(parsed.Entities[1].Parameters[0].AsInteger()).IsEqualTo(1L);
        await Assert.That(seen.Count).IsGreaterThanOrEqualTo(2);
        await Assert.That(seen[^1]).IsEqualTo(new StepReadProgress(exchange.Length, exchange.Length));
        await Assert.That(seen.Select(item => item.CharactersRead).SequenceEqual(seen.Select(item => item.CharactersRead).Order())).IsTrue();

        using var tokenSource = new CancellationTokenSource();
        Action cancel = () => StepPart21.Parse(exchange, progress: new ReadObserver(_ => tokenSource.Cancel()),
            cancellationToken: tokenSource.Token);
        await Assert.That(cancel).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_parse_the_pinned_cylinder_and_assembly_fixture_entity_tables()
    {
        var rust = await ReadRust();
        foreach (var (key, file) in new[] { ("closed-spline-cylinder", "closed-spline-cylinder.step"), ("assembly-extract", "assembly_extract.stp") })
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", file);
            var parsed = StepPart21.Parse(await File.ReadAllTextAsync(path));
            double[] counts = [parsed.Entities.Count, parsed.DuplicateIds.Length,
                parsed.Entities.Values.Count(entity => entity.Records.Length > 1), parsed.Entities.Keys.Last()];
            await Assert.That(counts.SequenceEqual(rust[key])).IsTrue().Because(key);
            await Assert.That(parsed.Header.FileName).IsEqualTo(file);
            await Assert.That(parsed.Header.Schemas.Length).IsGreaterThanOrEqualTo(1);
            if (key == "closed-spline-cylinder")
            {
                var spline = parsed.Entities[23];
                var weights = (StepParameter.List)spline.FindRecord("RATIONAL_B_SPLINE_CURVE")!.Parameters.Single();
                await Assert.That(weights.Items.Length).IsEqualTo(9);
                await Assert.That(weights.Items[1].AsNumber()).IsEqualTo(Math.Sqrt(.5));
            }
        }
    }

    private static string Data(string body) => $"ISO-10303-21;DATA;{body}ENDSEC;END-ISO-10303-21;";

    private static StepParseException ParseError(string text, StepParseOptions? options = null)
    {
        try
        {
            StepPart21.Parse(text, options);
        }
        catch (StepParseException error)
        {
            return error;
        }
        throw new InvalidOperationException("The exchange unexpectedly parsed.");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_exchange", "TEDTOOLKIT_STEP_EXCHANGE_SOLIDCORE_REFERENCE");

    private sealed class ReadObserver(Action<StepReadProgress> report) : IProgress<StepReadProgress>
    {
        public void Report(StepReadProgress value) => report(value);
    }
}
