// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts geometric validation property reading in SolidCore's solidcore-step/src/validation.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>A geometric validation quantity converted to millimeters and their powers.</summary>
public abstract record StepGeometricQuantity
{
    private StepGeometricQuantity() { }

    /// <summary>The volume of a part's solids in cubic millimeters.</summary>
    /// <param name="Value">The stated volume.</param>
    public sealed record Volume(double Value) : StepGeometricQuantity;

    /// <summary>The surface area of the part's solids in square millimeters.</summary>
    /// <param name="Value">The stated total area.</param>
    public sealed record Area(double Value) : StepGeometricQuantity;

    /// <summary>The outer surface area of the part's solids in square millimeters.</summary>
    /// <param name="Value">The stated area of the outer shells.</param>
    public sealed record WettedArea(double Value) : StepGeometricQuantity;

    /// <summary>The area of the part's independent surface models in square millimeters.</summary>
    /// <param name="Value">The stated sheet area.</param>
    public sealed record SheetArea(double Value) : StepGeometricQuantity;

    /// <summary>The solid center in part coordinates, in millimeters.</summary>
    /// <param name="Value">The stated solid center.</param>
    public sealed record Centre(Coordinate3 Value) : StepGeometricQuantity;

    /// <summary>The surface models' center in part coordinates, in millimeters.</summary>
    /// <param name="Value">The stated sheet center.</param>
    public sealed record SheetCentre(Coordinate3 Value) : StepGeometricQuantity;
}

/// <summary>A geometric figure stated for a STEP product definition.</summary>
/// <param name="PropertyId">The property definition entity ID.</param>
/// <param name="ProductDefinitionId">The part's product definition entity ID.</param>
/// <param name="Quantity">The normalized quantity stated in the representation.</param>
public sealed record StepGeometricValidationProperty(ulong PropertyId, ulong ProductDefinitionId, StepGeometricQuantity Quantity);

/// <summary>Reads geometric verification properties from the Part 21 representation of a part.</summary>
public static partial class StepGeometricValidation
{
    /// <summary>Reads supported volume, area and center observations for part definitions.</summary>
    /// <param name="exchange">The parsed STEP exchange.</param>
    /// <param name="cancellationToken">Cancels entity and representation traversal.</param>
    /// <returns>The figures in property-link and representation-item order, with repeated items counted once per part.</returns>
    /// <remarks>Malformed values and unsupported units are skipped individually. Properties of occurrences and shape
    /// aspects are excluded. The original entity IDs are preserved.</remarks>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    public static ImmutableArray<StepGeometricValidationProperty> ReadStated(StepExchange exchange,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        cancellationToken.ThrowIfCancellationRequested();
        var properties = ImmutableArray.CreateBuilder<StepGeometricValidationProperty>();
        var seen = new HashSet<(ulong Definition, ulong Item)>();
        var contextLengths = new Dictionary<ulong, double>();
        foreach (var entity in exchange.Entities.Values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (entity.FindRecord("PROPERTY_DEFINITION_REPRESENTATION") is not { } link ||
                link.Parameters.ElementAtOrDefault(0) is not Reference property ||
                link.Parameters.ElementAtOrDefault(1) is not Reference representation ||
                Find(exchange, property.Id)?.FindRecord("PROPERTY_DEFINITION") is not { } definition ||
                !Named(definition.Parameters.ElementAtOrDefault(0), "geometric validation property") ||
                definition.Parameters.ElementAtOrDefault(2) is not Reference shape ||
                Find(exchange, shape.Id)?.FindRecord("PRODUCT_DEFINITION_SHAPE")?.Parameters.ElementAtOrDefault(2) is not Reference product ||
                Find(exchange, product.Id) is not { } part ||
                part.FindRecord("PRODUCT_DEFINITION") is null && part.FindRecord("PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS") is null ||
                Find(exchange, representation.Id) is not { } rep ||
                ReadRepresentation(rep) is not { } values ||
                values.ElementAtOrDefault(1) is not List items)
                continue;

            var length = 1d;
            if (values.ElementAtOrDefault(2) is Reference context && !contextLengths.TryGetValue(context.Id, out length))
            {
                length = ContextLength(exchange, context.Id);
                contextLengths.Add(context.Id, length);
            }
            foreach (var item in items.Items)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (item is Reference member && seen.Add((product.Id, member.Id)) &&
                    Find(exchange, member.Id) is { } figure && ReadQuantity(exchange, figure, length) is { } quantity)
                    properties.Add(new(property.Id, product.Id, quantity));
            }
        }
        return properties.ToImmutable();
    }

    private static ImmutableArray<StepParameter>? ReadRepresentation(StepEntity entity)
    {
        if (entity.Records.Length > 1)
            return (entity.FindRecord("REPRESENTATION") ?? entity.Records.FirstOrDefault(record =>
                record.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) && record.Parameters.Length >= 3))?.Parameters;
        return entity.Name.EndsWith("REPRESENTATION", StringComparison.Ordinal) ? entity.Parameters : null;
    }

    private static StepGeometricQuantity? ReadQuantity(StepExchange exchange, StepEntity entity, double length)
    {
        var complex = entity.Records.Length > 1;
        var name = complex ? entity.FindRecord("REPRESENTATION_ITEM")?.Parameters.ElementAtOrDefault(0) :
            entity.Parameters.ElementAtOrDefault(0);
        if (entity.FindRecord("CARTESIAN_POINT") is { } point)
        {
            if (point.Parameters.ElementAtOrDefault(complex ? 0 : 1) is not List coordinates ||
                coordinates.Items.Length != 3 || coordinates.Items[0].AsNumber() is not { } x ||
                coordinates.Items[1].AsNumber() is not { } y || coordinates.Items[2].AsNumber() is not { } z)
                return null;
            var value = new Coordinate3(x * length, y * length, z * length);
            if (!double.IsFinite(value.X) || !double.IsFinite(value.Y) || !double.IsFinite(value.Z))
                return null;
            return Named(name, "centre point") ? new StepGeometricQuantity.Centre(value)
                : Named(name, "surface centre point") ? new StepGeometricQuantity.SheetCentre(value) : null;
        }

        if (entity.FindRecord("MEASURE_REPRESENTATION_ITEM") is not { } item)
            return null;
        var fields = complex ? entity.FindRecord("MEASURE_WITH_UNIT")?.Parameters ?? [] : item.Parameters;
        var offset = complex ? 0 : 1;
        if (fields.ElementAtOrDefault(offset) is not Typed { Arguments.Length: 1 } number ||
            number.AsNumber() is not { } measure ||
            fields.ElementAtOrDefault(offset + 1) is not Reference unit)
            return null;
        var dimension = number.Name switch
        {
            "VOLUME_MEASURE" => 3,
            "AREA_MEASURE" => 2,
            _ => 0,
        };
        if (dimension == 0 || ReadDerivedLengthFactor(exchange, unit.Id, dimension) is not { } factor ||
            !double.IsFinite(measure *= factor))
            return null;

        if (dimension == 3)
            return Named(name, "volume measure") ? new StepGeometricQuantity.Volume(measure) : null;
        if (Named(name, "surface area measure"))
            return new StepGeometricQuantity.Area(measure);
        if (Named(name, "wetted area measure"))
            return new StepGeometricQuantity.WettedArea(measure);
        return Named(name, "independent surface area measure") ? new StepGeometricQuantity.SheetArea(measure) : null;
    }

    private static double? ReadDerivedLengthFactor(StepExchange exchange, ulong id, int dimension)
    {
        var unit = Find(exchange, id);
        var list = (unit?.FindRecord("DERIVED_UNIT")?.Parameters.ElementAtOrDefault(0) as List) ??
            (unit?.FindRecord("AREA_UNIT")?.Parameters.ElementAtOrDefault(0) as List) ??
            (unit?.FindRecord("VOLUME_UNIT")?.Parameters.ElementAtOrDefault(0) as List);
        if (list is null)
            return null;

        var product = 1d;
        var exponent = 0L;
        foreach (var candidate in list.Items)
        {
            if (candidate is not Reference link || Find(exchange, link.Id)?.FindRecord("DERIVED_UNIT_ELEMENT") is not { } element ||
                element.Parameters.ElementAtOrDefault(0) is not Reference lengthUnit ||
                element.Parameters.ElementAtOrDefault(1)?.AsInteger() is not { } power || power is < -3 or > 3 ||
                StepFileUnitReader.TryReadLengthFactor(exchange, lengthUnit.Id) is not { } scale)
                return null;
            exponent += power;
            product *= Math.Pow(scale, power);
        }
        return exponent == dimension && product > 0 && double.IsFinite(product) ? product : null;
    }

    private static double ContextLength(StepExchange exchange, ulong id)
    {
        var length = 1d;
        if (Find(exchange, id)?.FindRecord("GLOBAL_UNIT_ASSIGNED_CONTEXT")?.Parameters.ElementAtOrDefault(0) is List units)
            foreach (var unit in units.Items)
                if (unit is Reference reference && StepFileUnitReader.TryReadLengthFactor(exchange, reference.Id) is { } factor)
                    length = factor;
        return length;
    }

    private static StepEntity? Find(StepExchange exchange, ulong id) =>
        exchange.Entities.TryGetValue(id, out var entity) ? entity : null;

    private static bool Named(StepParameter? parameter, string name) =>
        parameter is Text text && string.Equals(text.Value.Trim(), name, StringComparison.OrdinalIgnoreCase);
}
