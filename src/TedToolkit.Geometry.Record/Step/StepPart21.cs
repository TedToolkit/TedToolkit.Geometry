// Adapts SolidCore's solidcore-record/src/step/p21.rs. See NOTICE.

using System.Collections.Immutable;
using System.Globalization;
using System.Text;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>Reads the text exchange structure used by STEP geometric data.</summary>
public static partial class StepPart21
{
    internal const int MaxParameterDepth = 64;
    internal const int MaxComplexParts = 64;

    internal static bool IsKeywordCharacter(char value) => char.IsAsciiLetterOrDigit(value) || value is '_' or '-';

    /// <summary>Parses the header and DATA instances from a Part 21 exchange.</summary>
    /// <param name="text">The decoded exchange text. A leading byte-order mark is optional.</param>
    /// <param name="options">The resource limits, or null for the defaults.</param>
    /// <param name="progress">An optional observer of the text position.</param>
    /// <param name="cancellationToken">A token used to cancel the parse.</param>
    /// <returns>The immutable exchange and any duplicate instance IDs.</returns>
    /// <exception cref="ArgumentNullException">The text is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A configured limit is negative.</exception>
    /// <exception cref="StepParseException">The exchange is malformed or a resource limit is exceeded.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public static StepExchange Parse(string text, StepParseOptions? options = null, IProgress<StepReadProgress>? progress = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(text);
        options ??= new();
        var defaultCount = StepParseOptions.DefaultCount(options.MaxUtf8Bytes);
        var entities = options.MaxEntities ?? defaultCount;
        var records = options.MaxRecords ?? defaultCount;
        var parameters = options.MaxParameters ?? defaultCount;
        if (options.MaxUtf8Bytes < 0 || entities < 0 || records < 0 || parameters < 0)
            throw new ArgumentOutOfRangeException(nameof(options), "STEP parse limits cannot be negative.");

        cancellationToken.ThrowIfCancellationRequested();
        if (ExceedsUtf8Limit(text, options.MaxUtf8Bytes, cancellationToken))
            throw new StepParseException(StepParseError.TextLimit, $"STEP text exceeds {options.MaxUtf8Bytes} UTF-8 bytes.");
        return new Parser(text, entities, records, parameters, progress, cancellationToken).Parse();
    }

    private static bool ExceedsUtf8Limit(string text, int limit, CancellationToken cancellation)
    {
        if (text.Length > limit)
            return true;
        if (text.Length <= limit / 3)
            return false;
        const int chunkSize = 64 * 1024;
        for (var offset = 0; offset < text.Length;)
        {
            cancellation.ThrowIfCancellationRequested();
            var count = Math.Min(chunkSize, text.Length - offset);
            if (offset + count < text.Length && char.IsHighSurrogate(text[offset + count - 1]))
                count--;
            var bytes = Encoding.UTF8.GetByteCount(text.AsSpan(offset, count));
            if (bytes > limit)
                return true;
            limit -= bytes;
            offset += count;
        }
        return false;
    }

    private sealed partial class Parser(string text, int maxEntities, int maxRecords, int maxParameters,
        IProgress<StepReadProgress>? progress, CancellationToken cancellation)
    {
        private static readonly StepParameter Omitted = new StepParameter.Omitted();
        private static readonly StepParameter Derived = new StepParameter.Derived();

        private readonly ImmutableSortedDictionary<ulong, StepEntity>.Builder _instances =
            ImmutableSortedDictionary.CreateBuilder<ulong, StepEntity>();
        private readonly ImmutableArray<ulong>.Builder _duplicates = ImmutableArray.CreateBuilder<ulong>();
        private StepHeader _header = new();
        private int _position;
        private int _linePosition;
        private int _line = 1;
        private int _parameterCount;
        private int _recordCount;
        private int _entityCount;

        private bool AtEnd => _position == text.Length;
        private char Current => AtEnd ? '\0' : text[_position];

        internal StepExchange Parse()
        {
            if (Current == '\uFEFF')
                _position++;
            SkipTrivia();
            if (!IsKeywordCharacter(Current) || ReadKeyword() != "ISO-10303-21")
                throw new StepParseException(StepParseError.InvalidSignature, "The STEP exchange signature is missing.");
            Expect(';');
            ReportProgress();

            while (true)
            {
                SkipTrivia();
                if (AtEnd)
                    throw new StepParseException(StepParseError.MissingEnd, "The STEP exchange has no closing marker.");
                var section = ReadKeyword();
                switch (section)
                {
                    case "HEADER":
                        ReadHeader();
                        break;
                    case "DATA":
                        ReadData();
                        break;
                    case "ANCHOR":
                    case "REFERENCE":
                    case "SIGNATURE":
                        SkipOptionalSection();
                        break;
                    case "END-ISO-10303-21":
                        Expect(';');
                        ReportProgress();
                        return new StepExchange(_header, _instances.ToImmutable(), _duplicates.ToImmutable());
                    default:
                        throw Syntax($"Unexpected section '{section}'.");
                }
            }
        }

        private void ReadHeader()
        {
            Expect(';');
            while (true)
            {
                SkipTrivia();
                var start = _position;
                var startLine = CurrentLine();
                string? name = null;
                ImmutableArray<StepParameter> values;
                try
                {
                    name = ReadKeyword();
                    if (name == "DATA")
                        throw Syntax("Expected ENDSEC before DATA.");
                    if (name == "ENDSEC")
                    {
                        Expect(';');
                        return;
                    }
                    Expect('(');
                    values = ReadList(1);
                    Expect(';');
                }
                catch (StepParseException error) when (error.Error == StepParseError.Syntax && name != "DATA")
                {
                    if (!TryResumeHeader(start))
                        throw;
                    _linePosition = start;
                    _line = startLine;
                    continue;
                }
                ApplyHeader(name, values);
            }
        }

        private bool TryResumeHeader(int start)
        {
            while (start < text.Length)
            {
                var newline = text.IndexOf('\n', start);
                if (newline < 0)
                    return false;
                start = newline + 1;
                while (start < text.Length && text[start] is ' ' or '\t' or '\r')
                    start++;
                if (start < text.Length && char.IsAsciiLetter(text[start]))
                {
                    _position = start;
                    return true;
                }
            }
            return false;
        }

        private void ApplyHeader(string name, ImmutableArray<StepParameter> values)
        {
            switch (name)
            {
                case "FILE_SCHEMA" when values.ElementAtOrDefault(0) is StepParameter.List schema:
                    _header = _header with { Schemas = TextItems(schema) };
                    break;
                case "FILE_DESCRIPTION":
                    if (values.ElementAtOrDefault(0) is StepParameter.List description)
                        _header = _header with { Descriptions = TextItems(description) };
                    if (values.ElementAtOrDefault(1) is StepParameter.Text level)
                        _header = _header with { ImplementationLevel = level.Value };
                    break;
                case "FILE_NAME":
                    _header = _header with
                    {
                        FileName = ValueAt(0),
                        Timestamp = ValueAt(1),
                        Authors = ListAt(2),
                        Organizations = ListAt(3),
                        PreprocessorVersion = ValueAt(4),
                        OriginatingSystem = ValueAt(5),
                        Authorization = ValueAt(6),
                    };
                    break;
            }

            string ValueAt(int index) => (values.ElementAtOrDefault(index) as StepParameter.Text)?.Value ?? "";
            ImmutableArray<string> ListAt(int index) =>
                values.ElementAtOrDefault(index) is StepParameter.List list ? TextItems(list) : [];
            static ImmutableArray<string> TextItems(StepParameter.List list) =>
                [.. list.Items.OfType<StepParameter.Text>().Select(item => item.Value)];
        }

        private void ReadData()
        {
            if (Eat('('))
                ReadList(1);
            Expect(';');
            while (Eat('#'))
            {
                if (_entityCount >= maxEntities)
                    throw new StepParseException(StepParseError.EntityLimit, $"STEP instance count exceeds {maxEntities}.");

                var id = ReadId("entity ID");
                Expect('=');
                var parts = Eat('(') ? ReadComplexInstance() : [ReadRecord()];
                Expect(';');
                if (!_instances.TryAdd(id, new StepEntity(id, parts)))
                    _duplicates.Add(id);
                if (_entityCount++ % 4096 == 0)
                    ReportProgress();
            }
            var marker = ReadKeyword();
            if (marker != "ENDSEC")
                throw Syntax($"Unexpected '{marker}' in DATA.");
            Expect(';');
        }

        private ImmutableArray<StepRecord> ReadComplexInstance()
        {
            var parts = ImmutableArray.CreateBuilder<StepRecord>();
            while (!Eat(')'))
            {
                if (parts.Count == MaxComplexParts)
                    throw Syntax("The complex instance has too many components.");
                parts.Add(ReadRecord());
            }
            return parts.ToImmutable();
        }

        private StepRecord ReadRecord()
        {
            if (_recordCount >= maxRecords)
                throw new StepParseException(StepParseError.RecordLimit, $"STEP DATA record count exceeds {maxRecords}.");
            _recordCount++;
            var name = ExpandShortName(ReadKeyword());
            Expect('(');
            if (name == "FILL_AREA_STYLE" && Eat(','))
            {
                // KOMPAS-3D can leave the name blank before the fill styles aggregate.
                CountParameter();
                SkipTrivia();
                if (Current != '(')
                    throw Syntax("Expected the fill styles list.");
                var styles = ReadParameter(1);
                Expect(')');
                return new StepRecord(name, [new StepParameter.Text(""), styles]);
            }
            return new StepRecord(name, ReadList(1));
        }

        private ImmutableArray<StepParameter> ReadList(int depth)
        {
            if (Eat(')'))
                return [];
            var values = ImmutableArray.CreateBuilder<StepParameter>();
            do
                values.Add(ReadParameter(depth));
            while (Eat(','));
            Expect(')');
            return values.ToImmutable();
        }

        private StepParameter ReadParameter(int depth)
        {
            if (depth > MaxParameterDepth)
                throw Syntax("The parameter lists are nested too deeply.");
            CountParameter();
            SkipTrivia();
            switch (Current)
            {
                case '$':
                    _position++;
                    return Omitted;
                case '*':
                    _position++;
                    return Derived;
                case '#':
                    _position++;
                    return new StepParameter.Reference(ReadId("entity reference"));
                case '(':
                    _position++;
                    return new StepParameter.List(ReadList(depth + 1));
                case '\'':
                    _position++;
                    return new StepParameter.Text(ReadText());
                case '"':
                    _position++;
                    return new StepParameter.Binary(ReadToDelimiter('"'));
                case '.' when IsEnumerationStart():
                    _position++;
                    return new StepParameter.Enumeration(ReadToDelimiter('.').Trim().ToUpperInvariant());
                case var current when char.IsAsciiDigit(current) || current is '+' or '-' or '.':
                    return ReadNumber();
                case var current when char.IsAsciiLetter(current) || current == '!':
                    var name = ReadKeyword();
                    Expect('(');
                    return new StepParameter.Typed(name, ReadList(depth + 1));
                default:
                    throw Syntax(AtEnd ? "Unexpected end of file." : $"Unexpected character '{Current}'.");
            }
        }

        private void CountParameter()
        {
            if (_parameterCount >= maxParameters)
                throw new StepParseException(StepParseError.ParameterLimit, $"STEP parameter count exceeds {maxParameters}.");
            _parameterCount++;
        }

        private bool IsEnumerationStart() =>
            _position + 1 < text.Length && (char.IsAsciiLetter(text[_position + 1]) || text[_position + 1] == '_');

        private StepParameter ReadNumber()
        {
            var start = _position;
            while (char.IsAsciiDigit(Current) || Current is '+' or '-' or '.' or 'E' or 'e')
                _position++;
            var token = text.AsSpan(start, _position - start);
            if (token.IndexOfAny('.', 'E', 'e') < 0)
            {
                if (long.TryParse(token, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture, out var integer))
                    return new StepParameter.Integer(integer);
                throw Syntax("Invalid or out-of-range integer.");
            }
            if (double.TryParse(token, NumberStyles.Float, CultureInfo.InvariantCulture, out var real))
                return new StepParameter.Real(real);
            throw Syntax("Invalid real number.");
        }

        private ulong ReadId(string role)
        {
            var start = _position;
            while (char.IsAsciiDigit(Current))
                _position++;
            if (ulong.TryParse(text.AsSpan(start, _position - start), NumberStyles.None, CultureInfo.InvariantCulture, out var id))
                return id;
            throw Syntax($"Invalid {role}.");
        }

        private void SkipOptionalSection()
        {
            Expect(';');
            while (true)
            {
                SkipTrivia();
                if (AtEnd)
                    throw Syntax("The optional section has no closing ENDSEC.");
                if (Current == '\'')
                {
                    _position++;
                    SkipQuotedText();
                }
                else if (Current is '"' or '<')
                {
                    var delimiter = Current == '<' ? '>' : '"';
                    _position++;
                    SkipToDelimiter(delimiter);
                }
                else if (IsKeywordCharacter(Current))
                {
                    if (ReadKeyword() == "ENDSEC" && Eat(';'))
                        return;
                }
                else
                    _position++;
            }
        }

        private string ReadKeyword()
        {
            SkipTrivia();
            var start = _position;
            if (Current == '!')
                _position++;
            while (IsKeywordCharacter(Current))
                _position++;
            if (_position == start)
                throw Syntax("Expected a keyword.");
            return text[start.._position].ToUpperInvariant();
        }

        private bool Eat(char expected)
        {
            SkipTrivia();
            if (AtEnd || Current != expected)
                return false;
            _position++;
            return true;
        }

        private void Expect(char expected)
        {
            if (!Eat(expected))
                throw Syntax($"Expected '{expected}'.");
        }

        private void SkipTrivia()
        {
            cancellation.ThrowIfCancellationRequested();
            while (!AtEnd)
            {
                if (Current is ' ' or '\t' or '\r' or '\n' or '\f')
                    _position++;
                else if (text.AsSpan(_position).StartsWith("/*", StringComparison.Ordinal))
                {
                    var end = text.IndexOf("*/", _position + 2, StringComparison.Ordinal);
                    if (end < 0)
                        throw Syntax("Unterminated comment.");
                    _position = end + 2;
                }
                else
                    return;
            }
        }

        private void ReportProgress()
        {
            progress?.Report(new StepReadProgress(_position, text.Length));
            cancellation.ThrowIfCancellationRequested();
        }

        private StepParseException Syntax(string message) =>
            new(StepParseError.Syntax, message, CurrentLine());

        private int CurrentLine()
        {
            if (_position < _linePosition)
            {
                _line = 1;
                _linePosition = 0;
            }
            _line += text.AsSpan(_linePosition, _position - _linePosition).Count('\n');
            _linePosition = _position;
            return _line;
        }
    }
}
