// Adapts SolidCore's solidcore-record/src/step/p21.rs. See NOTICE.

using System.Collections.Immutable;
using System.Text;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>A value in an ISO 10303-21 exchange record.</summary>
public abstract record StepParameter
{
    private StepParameter() { }

    /// <summary>A signed integer.</summary>
    public sealed record Integer(long Value) : StepParameter;

    /// <summary>A floating-point number as read, including overflow to infinity.</summary>
    public sealed record Real(double Value) : StepParameter;

    /// <summary>A string with Part 21 escapes decoded.</summary>
    public sealed record Text(string Value) : StepParameter;

    /// <summary>An uppercase enumeration name without its enclosing dots.</summary>
    public sealed record Enumeration(string Name) : StepParameter;

    /// <summary>A reference to an entity instance.</summary>
    public sealed record Reference(ulong Id) : StepParameter;

    /// <summary>An ordered list of parameters.</summary>
    public sealed record List(ImmutableArray<StepParameter> Items) : StepParameter;

    /// <summary>A named, typed parameter holding its ordered arguments.</summary>
    public sealed record Typed(string Name, ImmutableArray<StepParameter> Arguments) : StepParameter;

    /// <summary>The contents of a binary literal.</summary>
    public sealed record Binary(string Value) : StepParameter;

    /// <summary>An omitted value written as <c>$</c>.</summary>
    public sealed record Omitted : StepParameter;

    /// <summary>A derived value written as <c>*</c>.</summary>
    public sealed record Derived : StepParameter;

    /// <summary>Reads an integer, finite real or single-argument typed number.</summary>
    public double? AsNumber()
    {
        StepParameter value = this;
        while (value is Typed { Arguments.Length: 1 } typed)
            value = typed.Arguments[0];
        return value switch
        {
            Integer integer => integer.Value,
            Real real when double.IsFinite(real.Value) => real.Value,
            _ => null,
        };
    }

    /// <summary>Reads an integer or an integral real with magnitude below 9e15.</summary>
    public long? AsInteger() => this switch
    {
        Integer integer => integer.Value,
        Real real when Math.Abs(real.Value) < 9e15 && Math.Truncate(real.Value) == real.Value => (long)real.Value,
        _ => null,
    };

    /// <summary>Reads a known logical value. Unknown and other values return null.</summary>
    public bool? AsBoolean() => this switch
    {
        Enumeration { Name: "T" } => true,
        Enumeration { Name: "F" } => false,
        _ => null,
    };
}

/// <summary>One named component of a simple or complex STEP instance.</summary>
public sealed record StepRecord(string Name, ImmutableArray<StepParameter> Parameters);

/// <summary>A STEP entity instance with its components in file order.</summary>
public sealed record StepEntity(ulong Id, ImmutableArray<StepRecord> Records)
{
    /// <summary>The first component's name, or the empty string when the instance has no components.</summary>
    public string Name => Records.IsDefaultOrEmpty ? "" : Records[0].Name;

    /// <summary>The first component's parameters, or an empty array.</summary>
    public ImmutableArray<StepParameter> Parameters => Records.IsDefaultOrEmpty ? [] : Records[0].Parameters;

    /// <summary>Returns the first component with the specified uppercase name.</summary>
    public StepRecord? FindRecord(string name)
    {
        if (!Records.IsDefaultOrEmpty)
            foreach (var record in Records)
                if (record.Name == name)
                    return record;
        return null;
    }
}

/// <summary>A reference from a DATA instance to an instance absent from the exchange.</summary>
/// <param name="EntityId">The instance containing the reference.</param>
/// <param name="TargetId">The missing instance ID.</param>
public readonly record struct StepDanglingReference(ulong EntityId, ulong TargetId);

/// <summary>The Part 21 file metadata and optional product identifiers for single-part exports.</summary>
public sealed record StepHeader
{
    /// <summary>The part number for a single-part export. Empty means unspecified.</summary>
    /// <remarks>Written on the DATA product. Read imported identifiers from the product definition.</remarks>
    public string PartNumber { get; init; } = "";
    /// <summary>The revision for a single-part export. Empty means unspecified.</summary>
    /// <remarks>Written on the DATA product definition formation.</remarks>
    public string Revision { get; init; } = "";

    /// <summary>The description lines.</summary>
    public ImmutableArray<string> Descriptions { get; init; } = [];
    /// <summary>The file's implementation level.</summary>
    public string ImplementationLevel { get; init; } = "";
    /// <summary>The file name supplied by the writer.</summary>
    public string FileName { get; init; } = "";
    /// <summary>The timestamp text supplied by the writer.</summary>
    public string Timestamp { get; init; } = "";
    /// <summary>The author names.</summary>
    public ImmutableArray<string> Authors { get; init; } = [];
    /// <summary>The organization names.</summary>
    public ImmutableArray<string> Organizations { get; init; } = [];
    /// <summary>The writer's preprocessor version.</summary>
    public string PreprocessorVersion { get; init; } = "";
    /// <summary>The system identified by the writer.</summary>
    public string OriginatingSystem { get; init; } = "";
    /// <summary>The authorization text.</summary>
    public string Authorization { get; init; } = "";
    /// <summary>The exchange schema names declared in FILE_SCHEMA.</summary>
    public ImmutableArray<string> Schemas { get; init; } = [];

    /// <summary>Resolves the application protocol declared in the first sixteen schema names.</summary>
    /// <returns>The first recognized protocol, its AP242 edition when known, and an informational warning when needed.</returns>
    public StepProtocolDeclaration GetDeclaredProtocol() => StepProtocolDeclaration.Read(Schemas);
}

/// <summary>An immutable Part 21 exchange with one table for all DATA sections.</summary>
public sealed class StepExchange
{
    internal StepExchange(StepHeader header, ImmutableSortedDictionary<ulong, StepEntity> entities,
        ImmutableArray<ulong> duplicateIds)
    {
        Header = header;
        Entities = entities;
        DuplicateIds = duplicateIds;
    }

    /// <summary>The file metadata.</summary>
    public StepHeader Header { get; }

    /// <summary>The first definition of each instance, enumerated in ID order.</summary>
    public ImmutableSortedDictionary<ulong, StepEntity> Entities { get; }

    /// <summary>Every redundant instance ID, in the order seen.</summary>
    public ImmutableArray<ulong> DuplicateIds { get; }

    /// <summary>Gets the decoded source label shared by all of the supplied faces.</summary>
    /// <param name="faceIds">The STEP instance IDs of the source faces. Repeated IDs are allowed.</param>
    /// <returns>The trimmed label, or <see langword="null"/> when the list is empty or a face has no matching label.</returns>
    /// <remarks>Labels are compared ordinally. Blank labels and ASCII case variants of <c>NONE</c> are absent.
    /// Each ID may refer through up to four <c>ORIENTED_FACE</c> wrappers to its original face.</remarks>
    public string? GetCommonFaceName(ReadOnlySpan<ulong> faceIds)
    {
        if (faceIds.IsEmpty)
            return null;
        var name = ReadFaceName(faceIds[0]);
        if (name.IsEmpty)
            return null;
        foreach (var id in faceIds[1..])
            if (!name.SequenceEqual(ReadFaceName(id)))
                return null;
        return name.ToString();
    }

    private ReadOnlySpan<char> ReadFaceName(ulong id)
    {
        const int maximumWrappers = 4;
        for (var depth = 0; depth <= maximumWrappers; depth++)
        {
            if (!Entities.TryGetValue(id, out var entity))
                return [];
            if (entity.Name == "ORIENTED_FACE" && entity.Parameters.ElementAtOrDefault(2) is StepParameter.Reference basis)
            {
                id = basis.Id;
                continue;
            }
            if (entity.Name is not ("ADVANCED_FACE" or "FACE_SURFACE" or "FACE") ||
                entity.Parameters.ElementAtOrDefault(0) is not StepParameter.Text label)
                return [];
            var name = label.Value.AsSpan().Trim();
            return name.Length == 4 && Ascii.IsValid(name) && name.Equals("NONE", StringComparison.OrdinalIgnoreCase) ? [] : name;
        }
        return [];
    }

    /// <summary>Finds unresolved references in the retained DATA instances.</summary>
    /// <param name="cancellationToken">Cancels traversal of the exchange records and parameters.</param>
    /// <returns>One result per unresolved occurrence, in entity ID, component, and parameter order.</returns>
    /// <remarks>References can resolve across DATA sections. The scan includes lists and typed arguments
    /// and checks reference targets independently of the STEP schema.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public ImmutableArray<StepDanglingReference> FindDanglingReferences(CancellationToken cancellationToken = default)
    {
        // Adapts the exchange-level traversal in SolidCore's step-export/src/validate.rs.
        cancellationToken.ThrowIfCancellationRequested();
        var missing = ImmutableArray.CreateBuilder<StepDanglingReference>();
        foreach (var (id, entity) in Entities)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var record in entity.Records)
                Inspect(id, record.Parameters);
        }
        return missing.ToImmutable();

        void Inspect(ulong source, ImmutableArray<StepParameter> parameters)
        {
            foreach (var parameter in parameters)
            {
                cancellationToken.ThrowIfCancellationRequested();
                switch (parameter)
                {
                    case StepParameter.Reference reference when !Entities.ContainsKey(reference.Id):
                        missing.Add(new(source, reference.Id));
                        break;
                    case StepParameter.List list:
                        Inspect(source, list.Items);
                        break;
                    case StepParameter.Typed typed:
                        Inspect(source, typed.Arguments);
                        break;
                }
            }
        }
    }
}
