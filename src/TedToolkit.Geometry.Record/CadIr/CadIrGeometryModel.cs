using System.Text.Json;

namespace TedToolkit.Geometry.Record.CadIr;

// This reader indexes the geometry graph without consuming unrelated product or presentation arenas.
internal sealed class CadIrGeometryModel
{
    internal const string WireVersion = "10";
    private static readonly string[] GeometryArenas =
        ["bodies", "regions", "shells", "faces", "loops", "coedges", "edges", "vertices", "points",
            "surfaces", "curves", "procedural_surfaces", "procedural_curves"];
    private readonly Dictionary<string, (string Arena, JsonElement Entity)> _entities = new(StringComparer.Ordinal);

    internal CadIrGeometryModel(JsonElement document)
    {
        var version = ReadText(document, "ir_version");
        if (version != WireVersion)
            throw new NotSupportedException($"CADIR wire version '{version}' is unsupported. Expected '{WireVersion}'.");
        var depth = ReadText(document, "decode_depth");
        if (depth is not ("container" or "geometry" or "full"))
            throw new JsonException($"CADIR decode depth '{depth}' is invalid.");
        if (ReadText(ReadObject(document, "units"), "length") != "millimeter")
            throw new NotSupportedException("CADIR geometry requires canonical millimeter units.");

        var tolerance = ReadNumber(Get(ReadObject(document, "tolerances"), "linear"));
        if (!(tolerance > 0))
            throw new JsonException("The CADIR linear tolerance must be positive.");
        Tolerance = Math.Clamp(tolerance, 1e-7, 1);
        var model = ReadObject(document, "model");
        _ = ReadArray(model, "subds");
        Bodies = ReadOptionalArray(model, "bodies");
        PointArena = model.TryGetProperty("points", out var points) ? points : default;
        foreach (var arena in GeometryArenas)
        {
            foreach (var entity in ReadOptionalArray(model, arena))
            {
                var id = ReadText(entity, "id");
                if (!_entities.TryAdd(id, (arena, entity)))
                    throw new JsonException($"CADIR geometry repeats the id '{id}'.");
            }
        }
    }

    internal JsonElement[] Bodies { get; }
    internal JsonElement PointArena { get; }
    internal double Tolerance { get; }

    internal JsonElement Find(string arena, string id) =>
        TryFind(arena, id, out var entity) ? entity :
            throw new JsonException($"The CADIR {arena} arena has no entry '{id}'.");

    internal bool TryFind(string arena, string id, out JsonElement entity)
    {
        if (_entities.TryGetValue(id, out var entry) && entry.Arena == arena)
        {
            entity = entry.Entity;
            return true;
        }
        entity = default;
        return false;
    }

    internal static JsonElement Get(JsonElement owner, string field) =>
        owner.ValueKind == JsonValueKind.Object && owner.TryGetProperty(field, out var value) ? value :
            throw new JsonException($"The CADIR geometry is missing '{field}'.");

    internal static JsonElement ReadObject(JsonElement owner, string field) =>
        Get(owner, field) is { ValueKind: JsonValueKind.Object } value ? value :
            throw new JsonException($"The CADIR '{field}' member must be an object.");

    internal static JsonElement[] ReadArray(JsonElement owner, string field) =>
        Get(owner, field) is { ValueKind: JsonValueKind.Array } value ? [.. value.EnumerateArray()] :
            throw new JsonException($"The CADIR '{field}' member must be an array.");

    internal static JsonElement[] ReadOptionalArray(JsonElement owner, string field) =>
        owner.ValueKind == JsonValueKind.Object && !owner.TryGetProperty(field, out _) ? [] : ReadArray(owner, field);

    internal static string ReadText(JsonElement owner, string field) => ReadText(Get(owner, field));

    internal static string ReadText(JsonElement value) =>
        value.ValueKind == JsonValueKind.String && value.GetString() is { } text && !string.IsNullOrWhiteSpace(text) ? text :
            throw new JsonException("A CADIR geometry identifier or tag must be a nonblank string.");

    internal static double ReadNumber(JsonElement value) =>
        value.ValueKind == JsonValueKind.Number && value.TryGetDouble(out var number) && double.IsFinite(number) ? number :
            throw new JsonException("A CADIR geometry coordinate or tolerance must be finite.");

    internal static double ReadOptionalTolerance(JsonElement entity)
    {
        if (!entity.TryGetProperty("tolerance", out var value))
            return 0;
        var tolerance = ReadNumber(value);
        return tolerance > 0 ? tolerance : throw new JsonException("A CADIR entity tolerance must be positive.");
    }

    internal static Coordinate3 ReadCoordinate(JsonElement owner, string field) => ReadCoordinate(ReadObject(owner, field));

    internal static Coordinate3 ReadCoordinate(JsonElement value) =>
        new(ReadNumber(Get(value, "x")), ReadNumber(Get(value, "y")), ReadNumber(Get(value, "z")));
}
