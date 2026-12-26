// Adapts Writer and the literal encoders in SolidCore's solidcore-step/src/write.rs. See NOTICE.

using System.Collections.Immutable;
using System.Globalization;
using System.Text;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>Builds a STEP Part 21 exchange with instance IDs assigned in insertion order, starting at one.</summary>
/// <remarks>
/// Use shared instances for geometry and distinct instances for entities with an independent identity.
/// References are written as supplied, including forward references. Synchronize access when sharing a writer across threads.
/// </remarks>
public sealed class StepPart21Writer
{
    private readonly List<string> _entities = [];
    private readonly Dictionary<string, ulong> _shared = new(StringComparer.Ordinal);

    /// <summary>Gets the number of data instances emitted by the writer.</summary>
    public int Count => _entities.Count;

    /// <summary>Gets the number of nonfinite reals replaced with zero in successful additions, including shared additions.</summary>
    public long NonFiniteRealCount { get; private set; }

    /// <summary>Adds an entity, reusing an identical instance previously added for sharing.</summary>
    /// <param name="name">The entity's Part 21 keyword.</param>
    /// <param name="parameters">The parameters in schema order.</param>
    /// <returns>The shared instance ID.</returns>
    /// <exception cref="ArgumentException">An entity or parameter cannot be represented within Part 21 syntax and nesting limits.</exception>
    public ulong AddShared(string name, params ReadOnlySpan<StepParameter> parameters) => AddSimple(name, parameters, share: true);

    /// <summary>Adds a new entity with its own instance ID, even when its body matches another instance.</summary>
    /// <param name="name">The entity's Part 21 keyword.</param>
    /// <param name="parameters">The parameters in schema order.</param>
    /// <returns>The new instance ID.</returns>
    /// <exception cref="ArgumentException">An entity or parameter cannot be represented within Part 21 syntax and nesting limits.</exception>
    public ulong AddDistinct(string name, params ReadOnlySpan<StepParameter> parameters) => AddSimple(name, parameters, share: false);

    /// <summary>Adds a shared complex entity with its components emitted in ordinal keyword order.</summary>
    /// <param name="components">The component records and their parameters.</param>
    /// <returns>The complex instance ID.</returns>
    /// <exception cref="ArgumentException">A component or parameter is invalid, or a component or nesting limit is exceeded.</exception>
    public ulong AddComplex(params ReadOnlySpan<StepRecord> components)
    {
        if (components.Length > StepPart21.MaxComplexParts)
            throw new ArgumentException("The complex instance has too many components.", nameof(components));
        var body = new StringBuilder().Append('(');
        var nonFinite = 0L;
        foreach (var record in components.ToArray().OrderBy(record => record?.Name, StringComparer.OrdinalIgnoreCase))
        {
            ArgumentNullException.ThrowIfNull(record);
            AppendRecord(body, record.Name, record.Parameters.AsSpan(), ref nonFinite);
        }
        return AddBody(body.Append(')').ToString(), nonFinite, share: true);
    }

    /// <summary>Writes the DATA instance lines with LF line endings.</summary>
    /// <returns>The lines, including a final line break when there are instances.</returns>
    public string WriteData() => AppendData(new StringBuilder()).ToString();

    /// <summary>Writes an exchange with a minimal standard header.</summary>
    /// <param name="fileName">The name recorded in the exchange header.</param>
    /// <param name="schemaName">The schema identifier recorded in the exchange header.</param>
    /// <returns>The complete exchange text.</returns>
    public string WriteFile(string fileName, string schemaName) => WriteFile(new StepHeader
    {
        FileName = fileName,
        Schemas = [schemaName],
        Descriptions = [""],
        ImplementationLevel = "2;1",
        Authors = [""],
        Organizations = [""],
    });

    /// <summary>Writes a complete exchange with the provided file metadata and all data instances.</summary>
    /// <param name="header">The metadata for FILE_DESCRIPTION, FILE_NAME, and FILE_SCHEMA.</param>
    /// <returns>The complete exchange text with LF line endings.</returns>
    /// <exception cref="ArgumentNullException">The header or one of its text values is null.</exception>
    public string WriteFile(StepHeader header)
    {
        ArgumentNullException.ThrowIfNull(header);
        var output = new StringBuilder("ISO-10303-21;\nHEADER;\n");
        var nonFinite = 0L;
        AppendRecord(output, "FILE_DESCRIPTION", [TextList(header.Descriptions), new StepParameter.Text(header.ImplementationLevel)], ref nonFinite);
        output.Append(";\n");
        AppendRecord(output, "FILE_NAME", [new StepParameter.Text(header.FileName), new StepParameter.Text(header.Timestamp),
            TextList(header.Authors), TextList(header.Organizations), new StepParameter.Text(header.PreprocessorVersion),
            new StepParameter.Text(header.OriginatingSystem), new StepParameter.Text(header.Authorization)], ref nonFinite);
        output.Append(";\n");
        AppendRecord(output, "FILE_SCHEMA", [TextList(header.Schemas)], ref nonFinite);
        AppendData(output.Append(";\nENDSEC;\nDATA;\n"));
        return output.Append("ENDSEC;\nEND-ISO-10303-21;\n").ToString();
    }

    /// <summary>Formats a real using an invariant round-trip representation with a decimal point.</summary>
    /// <param name="value">The real to encode. Nonfinite values use the token <c>0.</c>.</param>
    /// <returns>The Part 21 real token.</returns>
    public static string FormatReal(double value)
    {
        if (!double.IsFinite(value))
            return "0.";
        var text = value.ToString("R", CultureInfo.InvariantCulture);
        var separator = text.IndexOf('E');
        if (separator < 0)
            return text.Contains('.') ? text : text + ".0";

        var mantissa = text.AsSpan(0, separator);
        var exponent = int.Parse(text.AsSpan(separator + 1), CultureInfo.InvariantCulture);
        var dot = mantissa.Contains('.') ? "" : ".";
        return string.Create(CultureInfo.InvariantCulture, $"{mantissa}{dot}E{exponent}");
    }

    /// <summary>Formats a quoted string using Part 21 escaping.</summary>
    /// <param name="value">The text. Tab, line feed, and carriage return are escaped. Other ASCII control characters are omitted.</param>
    /// <returns>The quoted Part 21 string token.</returns>
    /// <remarks>Invalid UTF-16 code units are replaced with the Unicode replacement character.</remarks>
    /// <exception cref="ArgumentNullException">The text is null.</exception>
    public static string FormatString(string value) => AppendString(new StringBuilder(), value).ToString();

    private static StepParameter.List TextList(ImmutableArray<string> values) =>
        new(values.IsDefaultOrEmpty ? [] : [.. values.Select(value => (StepParameter)new StepParameter.Text(value))]);

    private ulong AddSimple(string name, ReadOnlySpan<StepParameter> parameters, bool share)
    {
        var body = new StringBuilder();
        var nonFinite = 0L;
        AppendRecord(body, name, parameters, ref nonFinite);
        return AddBody(body.ToString(), nonFinite, share);
    }

    private ulong AddBody(string body, long nonFinite, bool share)
    {
        NonFiniteRealCount += nonFinite;
        if (share && _shared.TryGetValue(body, out var existing))
            return existing;

        var id = (ulong)_entities.Count + 1;
        _entities.Add(body);
        if (share)
            _shared.Add(body, id);
        return id;
    }

    private StringBuilder AppendData(StringBuilder output)
    {
        for (var i = 0; i < _entities.Count; i++)
            output.Append(CultureInfo.InvariantCulture, $"#{i + 1}={_entities[i]};\n");
        return output;
    }

    private static void AppendRecord(StringBuilder output, string name, ReadOnlySpan<StepParameter> parameters, ref long nonFinite)
    {
        AppendKeyword(output, name);
        AppendParameters(output, parameters, 1, ref nonFinite);
    }

    private static void AppendParameters(StringBuilder output, ReadOnlySpan<StepParameter> values, int depth, ref long nonFinite)
    {
        if (depth > StepPart21.MaxParameterDepth && !values.IsEmpty)
            throw new ArgumentException("The parameter lists are nested too deeply.", nameof(values));
        output.Append('(');
        for (var i = 0; i < values.Length; i++)
        {
            if (i != 0)
                output.Append(',');
            switch (values[i])
            {
                case StepParameter.Integer integer:
                    output.Append(CultureInfo.InvariantCulture, $"{integer.Value}");
                    break;
                case StepParameter.Real real:
                    if (!double.IsFinite(real.Value))
                        nonFinite++;
                    output.Append(FormatReal(real.Value));
                    break;
                case StepParameter.Text value:
                    AppendString(output, value.Value);
                    break;
                case StepParameter.Enumeration enumeration:
                    output.Append('.');
                    AppendKeyword(output, enumeration.Name, enumeration: true);
                    output.Append('.');
                    break;
                case StepParameter.Reference reference:
                    output.Append(CultureInfo.InvariantCulture, $"#{reference.Id}");
                    break;
                case StepParameter.List list:
                    AppendParameters(output, list.Items.AsSpan(), depth + 1, ref nonFinite);
                    break;
                case StepParameter.Typed typed:
                    AppendKeyword(output, typed.Name);
                    AppendParameters(output, typed.Arguments.AsSpan(), depth + 1, ref nonFinite);
                    break;
                case StepParameter.Binary binary when binary.Value is not null && !binary.Value.Contains('"'):
                    output.Append('"').Append(binary.Value).Append('"');
                    break;
                case StepParameter.Omitted:
                    output.Append('$');
                    break;
                case StepParameter.Derived:
                    output.Append('*');
                    break;
                default:
                    throw new ArgumentException("Expected a Part 21 parameter with a valid literal value.", nameof(values));
            }
        }
        output.Append(')');
    }

    private static void AppendKeyword(StringBuilder output, string name, bool enumeration = false)
    {
        ArgumentException.ThrowIfNullOrEmpty(name);
        var start = !enumeration && name[0] == '!' ? 1 : 0;
        if (start == name.Length || !(char.IsAsciiLetter(name[start]) || (enumeration && name[start] == '_')))
            throw new ArgumentException("The Part 21 keyword has an invalid initial character.", nameof(name));
        if (start != 0)
            output.Append('!');
        foreach (var value in name.AsSpan(start))
        {
            if (!StepPart21.IsKeywordCharacter(value))
                throw new ArgumentException("The Part 21 keyword contains an invalid character.", nameof(name));
            output.Append(char.ToUpperInvariant(value));
        }
    }

    private static StringBuilder AppendString(StringBuilder output, string value)
    {
        ArgumentNullException.ThrowIfNull(value);
        output.Append('\'');
        foreach (var rune in value.EnumerateRunes())
        {
            switch (rune.Value)
            {
                case '\'':
                    output.Append("''");
                    break;
                case '\\':
                    output.Append(@"\\");
                    break;
                case >= ' ' and < 127:
                    output.Append((char)rune.Value);
                    break;
                case < 128 when rune.Value is not ('\t' or '\n' or '\r'):
                    break;
                case <= 0xFFFF:
                    output.Append(CultureInfo.InvariantCulture, $"\\X2\\{rune.Value:X4}\\X0\\");
                    break;
                default:
                    output.Append(CultureInfo.InvariantCulture, $"\\X4\\{rune.Value:X8}\\X0\\");
                    break;
            }
        }
        return output.Append('\'');
    }
}
