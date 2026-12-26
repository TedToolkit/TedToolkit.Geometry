// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCraft's crates/kernel-solidcore/src/step_in/mod.rs product_metadata,
// index, property_value and product_definition_of for part numbers and revisions.

using System.Collections.Immutable;
using System.Text;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Record.Step;

internal sealed class StepProductMetadataReader
{
    private const int MaximumTextBytes = 4096;

    private readonly StepExchange _exchange;
    private readonly Dictionary<ulong, Dictionary<string, string>> _properties = [];

    internal StepProductMetadataReader(StepExchange exchange)
    {
        _exchange = exchange;
        var links = new Dictionary<ulong, ulong>();
        foreach (var entity in exchange.Entities.Values)
            if (entity.Name == "PROPERTY_DEFINITION_REPRESENTATION" &&
                GetReference(entity, 0) is { } property && GetReference(entity, 1) is { } linkedRepresentation)
                links[property] = linkedRepresentation;

        if (links.Count == 0)
            return;
        foreach (var entity in exchange.Entities.Values)
        {
            if (entity.Name != "PROPERTY_DEFINITION" || !links.TryGetValue(entity.Id, out var representation) ||
                Key(ReadText(entity, 0)) is not { } key || GetReference(entity, 2) is not { } represented ||
                DefinitionOf(represented) is not { } definition || ReadPropertyValue(representation) is not { } value)
                continue;

            if (!_properties.TryGetValue(definition, out var properties))
                _properties.Add(definition, properties = []);
            // The first property with this normalized name wins, even if its text is unusable.
            properties.TryAdd(key, value);
        }
    }

    internal (string PartNumber, string Revision) Read(ulong definitionId)
    {
        var definition = Find(definitionId);
        var formation = GetReference(definition, 2) is { } formationId ? Find(formationId) : null;
        var product = GetReference(formation, 2) is { } productId ? Find(productId) : null;
        var properties = _properties.GetValueOrDefault(definitionId);

        var partNumber = ReadText(product, 0);
        if (!UsableIdentifier(partNumber, explicitPartNumber: false))
        {
            partNumber = properties?.GetValueOrDefault("part_number") ?? "";
            if (!UsableIdentifier(partNumber, explicitPartNumber: true))
            {
                partNumber = properties?.GetValueOrDefault("drawing_number") ?? "";
                if (!UsableIdentifier(partNumber, explicitPartNumber: true))
                    partNumber = "";
            }
        }

        var revision = properties?.GetValueOrDefault("revision") ?? "";
        if (!UsableIdentifier(revision, explicitPartNumber: false))
        {
            revision = ReadText(formation, 0);
            if (!UsableIdentifier(revision, explicitPartNumber: false))
                revision = "";
        }
        return (partNumber, revision);
    }

    private ulong? DefinitionOf(ulong id)
    {
        for (var depth = 0; depth < 3; depth++)
        {
            if (Find(id) is not { } entity)
                return null;
            if (entity.Name is "PRODUCT_DEFINITION" or "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS")
                return id;
            if (entity.Name is not ("PRODUCT_DEFINITION_SHAPE" or "SHAPE_ASPECT") ||
                GetReference(entity, 2) is not { } next)
                return null;
            id = next;
        }
        return null;
    }

    private string? ReadPropertyValue(ulong representationId)
    {
        if (Find(representationId) is not { } representation ||
            RepresentationParameters(representation) is not { } values ||
            values.ElementAtOrDefault(1) is not List items)
            return null;

        foreach (var reference in items.Items.OfType<Reference>())
        {
            if (Find(reference.Id) is not { } item)
                continue;
            var text = item.Name switch
            {
                "DESCRIPTIVE_REPRESENTATION_ITEM" => ReadText(item, 1),
                "REPRESENTATION_ITEM" => ReadText(item, 0),
                _ => "",
            };
            if (text.Length == 0 && item.Name == "DESCRIPTIVE_REPRESENTATION_ITEM")
                text = ReadText(item, 0);
            if (text.Length != 0)
                return text;
        }
        return null;
    }

    private static ImmutableArray<StepParameter>? RepresentationParameters(StepEntity entity)
    {
        if (entity.Records.Length > 1)
            return (entity.FindRecord("REPRESENTATION") ?? entity.Records.FirstOrDefault(record =>
                record.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) && record.Parameters.Length >= 3))?.Parameters;
        return entity.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) ? entity.Parameters : null;
    }

    private StepEntity? Find(ulong id) => _exchange.Entities.GetValueOrDefault(id);

    private static ulong? GetReference(StepEntity? entity, int index) =>
        (entity?.Parameters.ElementAtOrDefault(index) as Reference)?.Id;

    private static string ReadText(StepEntity? entity, int index) =>
        (entity?.Parameters.ElementAtOrDefault(index) as Text)?.Value.Trim() ?? "";

    private static string? Key(string name) => LowerAscii(name) switch
    {
        "part_number" or "part no" or "part number" => "part_number",
        "revision" or "rev" => "revision",
        "drawing_number" or "drawing no" or "drawing number" or "numer rysunku" => "drawing_number",
        _ => null,
    };

    private static bool UsableIdentifier(string text, bool explicitPartNumber)
    {
        var lower = LowerAscii(text);
        if (lower.Length == 0 || lower is "none" or "unknown" or "any" ||
            lower.Contains("step translator", StringComparison.Ordinal) || lower.Contains("step processor", StringComparison.Ordinal) ||
            !explicitPartNumber && GenericName(lower))
            return false;
        return Encoding.UTF8.GetByteCount(text) <= MaximumTextBytes &&
            !text.Any(character => char.IsControl(character) && character is not ('\t' or '\n' or '\r'));
    }

    private static bool GenericName(string lower)
    {
        if (lower.Length == 0 || lower[0] == '(' || lower is "import" or "unnamed")
            return true;
        var prefixLength = lower.StartsWith("body", StringComparison.Ordinal) ? 4 :
            lower.StartsWith("solid", StringComparison.Ordinal) || lower.StartsWith("shell", StringComparison.Ordinal) ? 5 : 0;
        if (prefixLength == 0)
            return false;
        foreach (var character in lower.AsSpan(prefixLength))
            if (!char.IsAsciiDigit(character) && character is not (' ' or '\t' or '\n' or '\r' or '\f' or '_' or '-' or '(' or ')'))
                return false;
        return true;
    }

    private static string LowerAscii(string text) => string.Create(text.Length, text, static (destination, source) =>
    {
        for (var index = 0; index < source.Length; index++)
        {
            var character = source[index];
            destination[index] = char.IsAsciiLetterUpper(character) ? (char)(character + ('a' - 'A')) : character;
        }
    });
}
