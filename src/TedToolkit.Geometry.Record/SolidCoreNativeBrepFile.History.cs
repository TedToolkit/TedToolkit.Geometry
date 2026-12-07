// Adapts history in solidcore-record/src/brep/{history,envelope}.rs. See NOTICE.

using System.Buffers;
using System.Text.Json;

namespace TedToolkit.Geometry.Record;

public sealed partial class SolidCoreNativeBrepFile
{
    /// <summary>Reads the body's optional exact face and edge history in canonical source order.</summary>
    /// <returns>The stored history, or null when absent.</returns>
    /// <exception cref="InvalidDataException">A source index is outside the managed range or a meeting side is empty.</exception>
    public BrepHistory? ReadHistory()
    {
        if (Optional(Metadata, "history") is not { } history)
            return null;
        var count = ReadHistoryIndex(Member(history, "operands"));
        var faces = Member(history, "faces").EnumerateArray().Select(face => new BrepFaceHistory(
            [..Member(face, "origins").EnumerateArray().Select(ReadFaceOrigin)], Kind(face, "change") switch
            {
                "kept" => BrepHistoryChange.Kept,
                "modified" => BrepHistoryChange.Modified,
                "split" => BrepHistoryChange.Split,
                "merged" => BrepHistoryChange.Merged,
                "generated" => BrepHistoryChange.Generated,
                _ => throw new InvalidDataException("The native history change kind is invalid."),
            }));
        var edges = Member(history, "edges").EnumerateArray().Select(edge => new BrepEdgeHistory(
            [..Member(edge, "faces").EnumerateArray().Select(ReadHistoryIndex)],
            [..Member(edge, "origins").EnumerateArray().Select(ReadEdgeOrigin)]));
        return new(count, [..faces], [..edges]);
    }

    /// <summary>Creates a wire document with the supplied exact history and the original geometry and other metadata.</summary>
    /// <param name="history">The result lineage in the wire geometry's table order. Null removes the history.</param>
    /// <returns>An independent wire document.</returns>
    /// <exception cref="InvalidDataException">The history does not fit the wire document's geometry, indices or encoding limits.</exception>
    public SolidCoreNativeBrepFile WithHistory(BrepHistory? history)
    {
        var buffer = new ArrayBufferWriter<byte>();
        using (var writer = new Utf8JsonWriter(buffer))
        {
            writer.WriteStartObject();
            foreach (var section in Payload.EnumerateObject())
            {
                if (!section.NameEquals("metadata"))
                {
                    section.WriteTo(writer);
                    continue;
                }
                writer.WriteStartObject("metadata");
                foreach (var property in section.Value.EnumerateObject())
                    if (!property.NameEquals("history"))
                        property.WriteTo(writer);
                if (history is not null)
                    WriteHistory(writer, history);
                writer.WriteEndObject();
            }
            writer.WriteEndObject();
        }
        using var document = JsonDocument.Parse(buffer.WrittenMemory);
        return FromPayload(document.RootElement);
    }

    private static int ReadHistoryIndex(JsonElement value) => (int)Unsigned(value, int.MaxValue);

    private static BrepHistoryFaceOrigin ReadFaceOrigin(JsonElement value) => Kind(value, "kind") switch
    {
        "face" => BrepHistoryFaceOrigin.Face(ReadHistoryIndex(Member(value, "operand")), ReadHistoryIndex(Member(value, "face"))),
        "offset" => BrepHistoryFaceOrigin.Offset(ReadHistoryIndex(Member(value, "operand")), ReadHistoryIndex(Member(value, "face"))),
        "edge" => BrepHistoryFaceOrigin.Edge(ReadHistoryIndex(Member(value, "operand")), ReadHistoryIndex(Member(value, "edge"))),
        "profile" => BrepHistoryFaceOrigin.Profile(ReadHistoryIndex(Member(value, "segment"))),
        "cap" => BrepHistoryFaceOrigin.Cap(Member(value, "end").GetBoolean()),
        _ => throw new InvalidDataException("The native face origin kind is invalid."),
    };

    private static BrepHistoryEdgeOrigin ReadEdgeOrigin(JsonElement value)
    {
        if (Kind(value, "kind") == "edge")
            return new BrepHistoryEdgeOrigin.Edge(ReadHistoryIndex(Member(value, "operand")), ReadHistoryIndex(Member(value, "edge")));
        var sides = Member(value, "sides");
        if (sides[0].GetArrayLength() == 0 || sides[1].GetArrayLength() == 0)
            throw new InvalidDataException("A history meeting side is empty.");
        return new BrepHistoryEdgeOrigin.Meeting(new(sides[0].EnumerateArray().Select(ReadFaceOrigin)),
            new(sides[1].EnumerateArray().Select(ReadFaceOrigin)));
    }

    private static void WriteHistory(Utf8JsonWriter writer, BrepHistory history)
    {
        writer.WriteStartObject("history");
        writer.WriteNumber("operands", history.OperandCount);
        writer.WriteStartArray("faces");
        foreach (var face in history.Faces)
        {
            writer.WriteStartObject();
            writer.WriteString("change", face.Change.ToString().ToLowerInvariant());
            writer.WritePropertyName("origins");
            WriteFaceOrigins(writer, face.Origins);
            writer.WriteEndObject();
        }
        writer.WriteEndArray();
        writer.WriteStartArray("edges");
        foreach (var edge in history.Edges)
        {
            writer.WriteStartObject();
            writer.WriteStartArray("faces");
            foreach (var face in edge.Faces)
                writer.WriteNumberValue(face);
            writer.WriteEndArray();
            writer.WriteStartArray("origins");
            foreach (var origin in edge.Origins)
            {
                writer.WriteStartObject();
                if (origin is BrepHistoryEdgeOrigin.Edge source)
                {
                    writer.WriteString("kind", "edge");
                    writer.WriteNumber("operand", source.OperandIndex);
                    writer.WriteNumber("edge", source.EdgeIndex);
                }
                else if (origin is BrepHistoryEdgeOrigin.Meeting meeting)
                {
                    writer.WriteString("kind", "meeting");
                    writer.WriteStartArray("sides");
                    WriteFaceOrigins(writer, meeting.First.Origins);
                    WriteFaceOrigins(writer, meeting.Second.Origins);
                    writer.WriteEndArray();
                }
                writer.WriteEndObject();
            }
            writer.WriteEndArray();
            writer.WriteEndObject();
        }
        writer.WriteEndArray();
        writer.WriteEndObject();
    }

    private static void WriteFaceOrigins(Utf8JsonWriter writer, IEnumerable<BrepHistoryFaceOrigin> origins)
    {
        writer.WriteStartArray();
        foreach (var origin in origins)
        {
            writer.WriteStartObject();
            writer.WriteString("kind", origin.Kind.ToString().ToLowerInvariant());
            if (origin.OperandIndex is int operand)
                writer.WriteNumber("operand", operand);
            switch (origin.Kind)
            {
                case BrepHistoryFaceOriginKind.Cap:
                    writer.WriteBoolean("end", origin.Index == 1);
                    break;
                case BrepHistoryFaceOriginKind.Profile:
                    writer.WriteNumber("segment", origin.Index);
                    break;
                default:
                    writer.WriteNumber(origin.Kind == BrepHistoryFaceOriginKind.Edge ? "edge" : "face", origin.Index);
                    break;
            }
            writer.WriteEndObject();
        }
        writer.WriteEndArray();
    }
}
