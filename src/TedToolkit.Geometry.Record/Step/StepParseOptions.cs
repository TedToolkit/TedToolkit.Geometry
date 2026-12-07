namespace TedToolkit.Geometry.Record.Step;

/// <summary>Sets the resource limits for one STEP text parse.</summary>
/// <remarks>Unspecified count limits default to 20 million and scale up with a raised text limit.</remarks>
public sealed record StepParseOptions
{
    /// <summary>The default file size limit in UTF-8 bytes.</summary>
    public const int DefaultMaxUtf8Bytes = 512 << 20;

    /// <summary>The maximum UTF-8 byte length of the input, including its BOM if present.</summary>
    public int MaxUtf8Bytes { get; init; } = DefaultMaxUtf8Bytes;

    /// <summary>The maximum number of instances, including duplicate IDs.</summary>
    public int? MaxEntities { get; init; }

    /// <summary>The maximum number of DATA records, including each part of every complex instance.</summary>
    public int? MaxRecords { get; init; }

    /// <summary>The maximum number of values, including lists, typed parameters, children and header values.</summary>
    public int? MaxParameters { get; init; }

    internal static int DefaultCount(int maxBytes) =>
        (int)(20_000_000L * Math.Max(DefaultMaxUtf8Bytes, maxBytes) / DefaultMaxUtf8Bytes);
}

/// <summary>Identifies a Part 21 parse failure.</summary>
public enum StepParseError
{
    /// <summary>The UTF-8 text length exceeds the configured limit.</summary>
    TextLimit,
    /// <summary>The file does not begin with its STEP signature.</summary>
    InvalidSignature,
    /// <summary>The closing exchange marker is missing.</summary>
    MissingEnd,
    /// <summary>The instance count exceeds the configured limit.</summary>
    EntityLimit,
    /// <summary>The component record count exceeds the configured limit.</summary>
    RecordLimit,
    /// <summary>The parameter count exceeds the configured limit.</summary>
    ParameterLimit,
    /// <summary>A part of the exchange structure has invalid syntax.</summary>
    Syntax,
}

/// <summary>Reports a malformed or oversized STEP exchange.</summary>
public sealed class StepParseException : FormatException
{
    internal StepParseException(StepParseError error, string message, int? line = null)
        : base(line is int number ? $"STEP syntax error at line {number}. {message}" : message)
    {
        Error = error;
        Line = line;
    }

    /// <summary>The kind of failure.</summary>
    public StepParseError Error { get; }

    /// <summary>The one-based line of a syntax error, when applicable.</summary>
    public int? Line { get; }
}

/// <summary>The text position reached while reading a STEP exchange.</summary>
/// <param name="CharactersRead">The number of UTF-16 code units read.</param>
/// <param name="TotalCharacters">The total input length in UTF-16 code units.</param>
public readonly record struct StepReadProgress(int CharactersRead, int TotalCharacters);
