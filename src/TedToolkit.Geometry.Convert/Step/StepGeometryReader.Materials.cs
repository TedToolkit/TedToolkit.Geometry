// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/material.rs and its strict unit conversions in units.rs.

using System.Collections.Immutable;
using System.Text;
using TedToolkit.Geometry.Record.Step;

using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>The part or set of shape-aspect items a material property describes.</summary>
public abstract record StepMaterialTarget
{
    private StepMaterialTarget() { }

    /// <summary>The material applies to every body of a product definition.</summary>
    /// <param name="ProductDefinitionId">The source product definition ID.</param>
    public sealed record Definition(ulong ProductDefinitionId) : StepMaterialTarget;

    /// <summary>The material applies to the items of a shape aspect.</summary>
    /// <param name="ProductDefinitionId">The owning product definition ID, if known.</param>
    /// <param name="ItemIds">The source item IDs in representation order, each included once.</param>
    public sealed record Items(ulong? ProductDefinitionId, ImmutableArray<ulong> ItemIds) : StepMaterialTarget;
}

/// <summary>A physical material stated by a STEP exchange.</summary>
/// <param name="Target">The part or represented items described by the property.</param>
/// <param name="Name">The stated material name, if any.</param>
/// <param name="DensityGramsPerCubicCentimeter">The stated density in grams per cubic centimeter, if available.</param>
public sealed record StepStatedMaterial(StepMaterialTarget Target, string? Name, double? DensityGramsPerCubicCentimeter);

public sealed partial class StepGeometryReader
{
    /// <summary>Reads physical materials specified as properties of STEP parts or shape-aspect items.</summary>
    /// <param name="exchange">The parsed Part 21 exchange.</param>
    /// <returns>Materials in property-link ID order, with the first usable name and density for each target.</returns>
    /// <remarks>Occurrence properties and unreadable densities are skipped. A name or density can be present on its own.</remarks>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    public static ImmutableArray<StepStatedMaterial> ReadMaterials(StepExchange exchange)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        var aspects = ReadMaterialAspectItems(exchange);
        var materials = new List<StepStatedMaterial>();
        foreach (var entity in exchange.Entities.Values)
        {
            if (entity.FindRecord("PROPERTY_DEFINITION_REPRESENTATION") is not { } link ||
                link.Parameters.ElementAtOrDefault(0) is not Reference property ||
                link.Parameters.ElementAtOrDefault(1) is not Reference representation ||
                exchange.Entities.GetValueOrDefault(property.Id)?.FindRecord("PROPERTY_DEFINITION") is not { } definition ||
                definition.Parameters.ElementAtOrDefault(0) is not Text type ||
                !Ascii.IsValid(type.Value.AsSpan().Trim()) ||
                !type.Value.AsSpan().Trim().Equals("material property", StringComparison.OrdinalIgnoreCase) ||
                definition.Parameters.ElementAtOrDefault(2) is not Reference subject ||
                ReadMaterialTarget(exchange, subject.Id, aspects) is not { } target ||
                ReadMaterialRepresentationItems(exchange.Entities.GetValueOrDefault(representation.Id)) is not { } items)
                continue;

            string? name = null;
            double? density = null;
            foreach (var item in items.Items.OfType<Reference>())
            {
                var source = exchange.Entities.GetValueOrDefault(item.Id);
                name ??= ReadMaterialName(source);
                density ??= ReadMaterialDensity(exchange, source);
            }
            if (name is null && density is null)
                continue;

            var existing = materials.FindIndex(material => SameMaterialTarget(material.Target, target));
            if (existing < 0)
            {
                materials.Add(new(target, name, density));
                continue;
            }

            var previous = materials[existing];
            materials[existing] = previous with
            {
                Name = previous.Name ?? name,
                DensityGramsPerCubicCentimeter = previous.DensityGramsPerCubicCentimeter ?? density,
            };
        }

        return [.. materials];
    }

    private static Dictionary<ulong, List<ulong>> ReadMaterialAspectItems(StepExchange exchange)
    {
        var aspects = new Dictionary<ulong, List<ulong>>();
        foreach (var entity in exchange.Entities.Values)
        {
            if (entity.FindRecord("SHAPE_DEFINITION_REPRESENTATION") is not { } link ||
                link.Parameters.ElementAtOrDefault(0) is not Reference shape ||
                link.Parameters.ElementAtOrDefault(1) is not Reference representation ||
                exchange.Entities.GetValueOrDefault(shape.Id)?.FindRecord("PROPERTY_DEFINITION")
                    ?.Parameters.ElementAtOrDefault(2) is not Reference aspect ||
                exchange.Entities.GetValueOrDefault(aspect.Id)?.FindRecord("SHAPE_ASPECT") is null ||
                ReadMaterialRepresentationItems(exchange.Entities.GetValueOrDefault(representation.Id)) is not { } items)
                continue;

            if (!aspects.TryGetValue(aspect.Id, out var distinct))
                aspects.Add(aspect.Id, distinct = []);
            foreach (var item in items.Items.OfType<Reference>())
                if (!distinct.Contains(item.Id))
                    distinct.Add(item.Id);
        }
        return aspects;
    }

    private static StepMaterialTarget? ReadMaterialTarget(StepExchange exchange, ulong id,
        Dictionary<ulong, List<ulong>> aspects)
    {
        if (FindMaterialProductDefinition(exchange, id) is { } definition)
            return new StepMaterialTarget.Definition(definition);
        if (!aspects.TryGetValue(id, out var items) || items.Count == 0)
            return null;
        var owner = exchange.Entities.GetValueOrDefault(id)?.FindRecord("SHAPE_ASPECT")
            ?.Parameters.ElementAtOrDefault(2) as Reference;
        return new StepMaterialTarget.Items(owner is null ? null : FindMaterialProductDefinition(exchange, owner.Id), [.. items]);
    }

    private static ulong? FindMaterialProductDefinition(StepExchange exchange, ulong id)
    {
        var entity = exchange.Entities.GetValueOrDefault(id);
        if (IsDefinition(entity))
            return id;
        return entity?.FindRecord("PRODUCT_DEFINITION_SHAPE")?.Parameters.ElementAtOrDefault(2) is Reference link &&
            IsDefinition(exchange.Entities.GetValueOrDefault(link.Id)) ? link.Id : null;

        static bool IsDefinition(StepEntity? entity) => entity?.FindRecord("PRODUCT_DEFINITION") is not null ||
            entity?.FindRecord("PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS") is not null;
    }

    private static bool SameMaterialTarget(StepMaterialTarget left, StepMaterialTarget right) => (left, right) switch
    {
        (StepMaterialTarget.Definition first, StepMaterialTarget.Definition second) =>
            first.ProductDefinitionId == second.ProductDefinitionId,
        (StepMaterialTarget.Items first, StepMaterialTarget.Items second) =>
            first.ProductDefinitionId == second.ProductDefinitionId && first.ItemIds.AsSpan().SequenceEqual(second.ItemIds.AsSpan()),
        _ => false,
    };

    private static List? ReadMaterialRepresentationItems(StepEntity? entity)
    {
        if (entity is null)
            return null;
        if (entity.Records.Length > 1)
        {
            var record = entity.FindRecord("REPRESENTATION") ?? entity.Records.FirstOrDefault(record =>
                record.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) && record.Parameters.Length >= 3);
            return record?.Parameters.ElementAtOrDefault(1) as List;
        }
        return entity.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal)
            ? entity.Parameters.ElementAtOrDefault(1) as List : null;
    }

    private static string? ReadMaterialName(StepEntity? item) =>
        item?.FindRecord("DESCRIPTIVE_REPRESENTATION_ITEM") is { } description
            ? ReadText(description.Parameters.ElementAtOrDefault(1)) ?? ReadText(description.Parameters.ElementAtOrDefault(0))
            : null;

    private static string? ReadText(StepParameter? parameter) =>
        parameter is Text item && item.Value.Trim() is { Length: > 0 } text ? text : null;

    private static double? ReadMaterialDensity(StepExchange exchange, StepEntity? entity)
    {
        if (entity is null || entity.FindRecord("MEASURE_REPRESENTATION_ITEM") is not { } item)
            return null;
        var complex = entity.Records.Length > 1;
        var fields = complex ? entity.FindRecord("MEASURE_WITH_UNIT")?.Parameters ?? [] : item.Parameters;
        var offset = complex ? 0 : 1;
        if (fields.ElementAtOrDefault(offset)?.AsNumber() is not { } value ||
            fields.ElementAtOrDefault(offset + 1) is not Reference unit ||
            ReadMaterialDensityFactors(exchange, unit.Id) is not { } factors)
            return null;

        var density = value * factors.Above / factors.Below;
        return density > 0 && double.IsFinite(density) ? density : null;
    }

    private static (double Above, double Below)? ReadMaterialDensityFactors(StepExchange exchange, ulong id)
    {
        if (exchange.Entities.GetValueOrDefault(id)?.FindRecord("DERIVED_UNIT")?.Parameters.ElementAtOrDefault(0) is not List elements)
            return null;
        var above = 1d;
        var below = 1d;
        long length = 0;
        var mass = 0;
        foreach (var element in elements.Items)
        {
            if (element is not Reference elementId ||
                exchange.Entities.GetValueOrDefault(elementId.Id)?.FindRecord("DERIVED_UNIT_ELEMENT") is not { } definition ||
                definition.Parameters.ElementAtOrDefault(0) is not Reference unit ||
                definition.Parameters.ElementAtOrDefault(1)?.AsInteger() is not { } exponent || exponent is < -3 or > 3)
                return null;

            if (ReadStrictMaterialUnit(exchange, unit.Id, MaterialUnit.Mass) is { } grams)
            {
                if (exponent != 1)
                    return null;
                mass++;
                above *= grams;
                continue;
            }
            if (ReadStrictMaterialUnit(exchange, unit.Id, MaterialUnit.Length) is not { } millimeters)
                return null;

            length += exponent;
            var centimeters = millimeters / 10d;
            // The allowed exponents match the multiplication order of SolidCore's binary powi.
            var factor = Math.Abs(exponent) switch
            {
                0 => 1d,
                1 => centimeters,
                2 => centimeters * centimeters,
                _ => centimeters * (centimeters * centimeters),
            };
            if (exponent < 0)
                below *= factor;
            else
                above *= factor;
        }

        return mass == 1 && length == -3 && above > 0 && below > 0 && double.IsFinite(above) && double.IsFinite(below)
            ? (above, below) : null;
    }

    private static double? ReadStrictMaterialUnit(StepExchange exchange, ulong id, MaterialUnit kind, int depth = 0)
    {
        const int maximumConversionDepth = 4;
        var (unitName, siName, scale) = kind == MaterialUnit.Mass ? ("MASS_UNIT", "GRAM", 1d) : ("LENGTH_UNIT", "METRE", 1000d);
        if (depth > maximumConversionDepth || exchange.Entities.GetValueOrDefault(id) is not { } unit || unit.FindRecord(unitName) is null)
            return null;
        if (unit.FindRecord("SI_UNIT") is { } si)
            return si.Parameters.ElementAtOrDefault(1) is Enumeration basis && basis.Name == siName
                ? (StepFileUnitReader.PrefixScale((si.Parameters.ElementAtOrDefault(0) as Enumeration)?.Name) ?? 1d) * scale : null;

        if (unit.FindRecord("CONVERSION_BASED_UNIT")?.Parameters.ElementAtOrDefault(1) is not Reference conversion ||
            exchange.Entities.GetValueOrDefault(conversion.Id) is not { } measure)
            return null;
        var factor = measure.Records.FirstOrDefault(record =>
            record.Name.EndsWith("MEASURE_WITH_UNIT", StringComparison.Ordinal) && record.Parameters.Length >= 2);
        var fields = factor?.Parameters ?? (kind == MaterialUnit.Length ? measure.Parameters : []);
        if (fields.ElementAtOrDefault(0)?.AsNumber() is not { } value ||
            fields.ElementAtOrDefault(1) is not Reference baseUnit ||
            ReadStrictMaterialUnit(exchange, baseUnit.Id, kind, depth + 1) is not { } baseFactor)
            return null;

        var result = value * baseFactor;
        return result > 0 && double.IsFinite(result) ? result : null;
    }

    private enum MaterialUnit { Mass, Length }
}
