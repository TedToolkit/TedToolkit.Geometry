using System.Text.Json;

namespace TedToolkit.Geometry.Record.CadIr;

// This reader indexes the geometry graph without consuming unrelated product or presentation arenas.
internal sealed class CadIrGeometryModel
{
    internal const string WireVersion = "10";
    internal const string InverseOwnershipWireVersion = "11";
    private static readonly string[] GeometryArenas =
        ["bodies", "regions", "shells", "faces", "loops", "coedges", "edges", "vertices", "points",
            "surfaces", "curves", "procedural_surfaces", "procedural_curves"];
    private readonly Dictionary<string, (string Arena, JsonElement Entity)> _entities = new(StringComparer.Ordinal);

    private readonly Dictionary<string, List<string>> _regionsByBody = new(StringComparer.Ordinal);
    private readonly Dictionary<string, List<string>> _facesByShell = new(StringComparer.Ordinal);

    internal CadIrGeometryModel(JsonElement document)
    {
        var version = ReadText(document, "ir_version");
        UsesInverseOwnership = version switch
        {
            WireVersion => false,
            InverseOwnershipWireVersion => true,
            _ => throw new NotSupportedException(
                $"CADIR wire version '{version}' is unsupported. Expected '{WireVersion}' or '{InverseOwnershipWireVersion}'."),
        };
        if (!UsesInverseOwnership)
        {
            var depth = ReadText(document, "decode_depth");
            if (depth is not ("container" or "geometry" or "full"))
                throw new JsonException($"CADIR decode depth '{depth}' is invalid.");
        }

        var units = ReadObject(document, "units");
        if (ReadText(units, "length") != "millimeter")
            throw new NotSupportedException("CADIR geometry requires canonical millimeter units.");
        var tolerances = ReadObject(document, "tolerances");
        var tolerance = ReadNumber(Get(tolerances, "linear"));
        if (!(tolerance > 0))
            throw new JsonException("The CADIR linear tolerance must be positive.");
        Tolerance = Math.Clamp(tolerance, 1e-7, 1);

        var geometry = UsesInverseOwnership ? ReadRevision11Geometry(document, units, tolerances) : ReadObject(document, "model");
        _ = GetArray(geometry, "subds");
        Bodies = UsesInverseOwnership ? ReadArray(geometry, "bodies") : ReadOptionalArray(geometry, "bodies");
        PointArena = geometry.TryGetProperty("points", out var points) ? points : default;
        foreach (var arena in GeometryArenas)
        {
            var entities = arena switch
            {
                "bodies" => Bodies,
                _ when UsesInverseOwnership => ReadArray(geometry, arena),
                _ => ReadOptionalArray(geometry, arena),
            };
            string? previous = null;
            foreach (var entity in entities)
            {
                var id = ReadText(entity, "id");
                if (UsesInverseOwnership)
                    CheckArenaOrder(arena, id, ref previous);
                if (!_entities.TryAdd(id, (arena, entity)))
                    throw new JsonException($"CADIR geometry repeats the id '{id}'.");
            }
        }
        if (UsesInverseOwnership)
        {
            CheckUnindexedArenaOrder(geometry, "pcurves");
            CheckUnindexedArenaOrder(geometry, "subds");
            IndexInverseOwnership(geometry);
        }
    }

    internal bool UsesInverseOwnership { get; }
    internal JsonElement[] Bodies { get; }
    internal JsonElement PointArena { get; }
    internal double Tolerance { get; }

    // CADIR 11 derives both lists in arena order, as in solidcore-cadir/src/lib.rs::Model::of.
    internal IEnumerable<string> ReadBodyRegions(JsonElement body, string id, CancellationToken cancellationToken)
    {
        if (UsesInverseOwnership)
        {
            foreach (var region in _regionsByBody.GetValueOrDefault(id) ?? [])
                yield return region;
            yield break;
        }

        foreach (var region in ReadArray(body, "regions"))
        {
            cancellationToken.ThrowIfCancellationRequested();
            yield return ReadText(region);
        }
    }

    internal IReadOnlyList<string> ReadShellFaces(string id) => _facesByShell.GetValueOrDefault(id) ?? [];

    internal (string Start, string End) ReadEdgeEnds(JsonElement edge)
    {
        if (UsesInverseOwnership)
        {
            if (!edge.TryGetProperty("ends", out _))
                throw new NotSupportedException($"CADIR edge '{ReadText(edge, "id")}' is closed without an endpoint vertex.");
            edge = ReadObject(edge, "ends");
        }
        return (ReadText(edge, "start"), ReadText(edge, "end"));
    }

    internal JsonElement ReadCarrierGeometry(JsonElement carrier)
    {
        var geometry = ReadObject(carrier, "geometry");
        if (!UsesInverseOwnership)
            return geometry;
        if (ReadText(geometry, "kind") != "solved")
            throw new NotSupportedException($"CADIR version 11 carrier '{ReadText(carrier, "id")}' requires solved geometry.");
        return ReadObject(geometry, "value");
    }

    internal bool HasUnstatedChildren(JsonElement entity) =>
        UsesInverseOwnership && entity.TryGetProperty("unstated", out _);

    private static JsonElement ReadRevision11Geometry(JsonElement document, JsonElement units, JsonElement tolerances)
    {
        var scope = ReadObject(document, "scope");
        var model = ReadBoolean(scope, "model");
        var design = ReadBoolean(scope, "design");
        var process = ReadBoolean(scope, "process");
        if (design && !model || process && !design)
            throw new JsonException("The CADIR 11 scope has inconsistent document classes.");
        _ = ReadBoolean(document, "fragment");
        _ = ReadObject(document, "model");
        _ = ReadObject(document, "design");
        _ = ReadObject(document, "process");
        _ = ReadObject(document, "native");
        if (ReadText(units, "angle") != "radian" || ReadText(units, "mass") != "kilogram" || ReadText(units, "time") != "second")
            throw new NotSupportedException("CADIR 11 geometry requires canonical radian, kilogram, and second units.");
        if (!(ReadNumber(Get(tolerances, "angular")) > 0))
            throw new JsonException("The CADIR angular tolerance must be positive.");
        return ReadObject(document, "geometry");
    }

    private static void CheckUnindexedArenaOrder(JsonElement geometry, string arena)
    {
        string? previous = null;
        foreach (var entity in GetArray(geometry, arena).EnumerateArray())
            CheckArenaOrder(arena, ReadText(entity, "id"), ref previous);
    }

    private static void CheckArenaOrder(string arena, string id, ref string? previous)
    {
        if (previous is not null && CompareUtf8Identities(previous, id) >= 0)
            throw new JsonException($"The CADIR 11 '{arena}' arena is out of canonical identity order at '{id}'.");
        previous = id;
    }

    private static int CompareUtf8Identities(string first, string second)
    {
        // UTF-8 byte order follows scalar order, including across the UTF-16 surrogate range.
        var left = first.EnumerateRunes();
        var right = second.EnumerateRunes();
        while (left.MoveNext())
        {
            if (!right.MoveNext())
                return 1;
            var order = left.Current.Value.CompareTo(right.Current.Value);
            if (order != 0)
                return order;
        }
        return right.MoveNext() ? -1 : 0;
    }

    private void IndexInverseOwnership(JsonElement geometry)
    {
        foreach (var body in Bodies)
            if (body.TryGetProperty("regions", out _))
                throw new JsonException("CADIR 11 derives body regions from region owners.");

        var statedShells = new HashSet<string>(StringComparer.Ordinal);
        foreach (var region in GetArray(geometry, "regions").EnumerateArray())
        {
            var id = IndexOwner(region, "body", "bodies", _regionsByBody);
            foreach (var reference in GetArray(region, "shells").EnumerateArray())
            {
                var shell = ReadText(reference);
                if (ReadText(Find("shells", shell), "region") != id || !statedShells.Add(shell))
                    throw new JsonException($"CADIR shell '{shell}' disagrees with its owning region or is listed more than once.");
            }
        }

        foreach (var shell in GetArray(geometry, "shells").EnumerateArray())
        {
            var id = ReadText(shell, "id");
            var region = Find("regions", ReadText(shell, "region"));
            if (!HasUnstatedChildren(region) && !statedShells.Contains(id))
                throw new JsonException($"CADIR shell '{id}' is missing from its owning region's shell list.");
        }

        foreach (var face in GetArray(geometry, "faces").EnumerateArray())
            IndexOwner(face, "shell", "shells", _facesByShell);

        string IndexOwner(JsonElement child, string role, string arena, Dictionary<string, List<string>> index)
        {
            var id = ReadText(child, "id");
            var owner = ReadText(child, role);
            if (!TryFind(arena, owner, out _))
                throw new JsonException($"CADIR entity '{id}' names a missing owning {role} '{owner}'.");
            if (!index.TryGetValue(owner, out var children))
                index.Add(owner, children = []);
            children.Add(id);
            return id;
        }
    }

    private static bool ReadBoolean(JsonElement owner, string field) => Get(owner, field).ValueKind switch
    {
        JsonValueKind.True => true,
        JsonValueKind.False => false,
        _ => throw new JsonException($"The CADIR '{field}' member must be a boolean."),
    };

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

    internal static JsonElement[] ReadArray(JsonElement owner, string field) => [.. GetArray(owner, field).EnumerateArray()];

    private static JsonElement GetArray(JsonElement owner, string field) =>
        Get(owner, field) is { ValueKind: JsonValueKind.Array } value ? value :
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
