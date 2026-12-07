// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the context and unit resolver in step-export/src/map.rs.
// Distance uncertainty selection follows solidcore-record/src/step/units.rs.

namespace TedToolkit.Geometry.Record.Step;

/// <summary>The scales and optional distance uncertainty selected for a STEP body.</summary>
/// <param name="MillimetersPerLengthUnit">The length factor.</param>
/// <param name="RadiansPerAngleUnit">The plane angle factor.</param>
/// <param name="DistanceUncertaintyMillimeters">The converted distance uncertainty, when stated.</param>
public sealed record StepFileUnits(double MillimetersPerLengthUnit = 1, double RadiansPerAngleUnit = 1,
    double? DistanceUncertaintyMillimeters = null);

/// <summary>A nonfatal issue with a STEP file or one of its entities.</summary>
public sealed record StepFileDiagnostic(ulong? EntityId, string Message);

internal static class StepFileUnitReader
{
    private const int MaximumTolerantUnitConversionDepth = 4;

    internal static double? TryReadLengthFactor(StepExchange exchange, ulong id)
    {
        try
        {
            return UnitFactor(exchange, id, 0) is (Quantity.Length, var scale) &&
                scale > 0 && double.IsFinite(scale) ? scale : null;
        }
        catch (StepGeometryDataException)
        {
            return null;
        }
    }

    internal static StepFileUnits Read(StepExchange exchange, ulong contextId)
    {
        var context = Entity(exchange, contextId);
        var length = 1d;
        var angle = 1d;
        foreach (var id in Assigned(context, "GLOBAL_UNIT_ASSIGNED_CONTEXT"))
        {
            switch (UnitFactor(exchange, id, 0))
            {
                case (Quantity.Length, var factor):
                    length = factor;
                    break;
                case (Quantity.Angle, var factor):
                    angle = factor;
                    break;
            }
        }
        if (!(length > 0 && angle > 0 && double.IsFinite(length) && double.IsFinite(angle)))
            throw new StepGeometryDataException(contextId, "The assigned unit factors must be positive and finite.");

        double? uncertainty = null;
        foreach (var id in Assigned(context, "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"))
        {
            var measure = Entity(exchange, id);
            if (measure.Records.Length != 1)
                throw new StepGeometryDataException(id, "Expected a simple uncertainty measure.");
            if (measure.Name != "UNCERTAINTY_MEASURE_WITH_UNIT")
                continue;
            if (measure.Parameters.Length < 2)
                throw new StepGeometryDataException(id, "The uncertainty measure is incomplete.");
            if (measure.Parameters[0].AsNumber() is not double value)
                continue;
            var unit = measure.Parameters[1] is StepParameter.Reference reference
                ? ReadTolerantUnit(exchange, reference.Id, 0)
                : null;
            if (unit is { } resolved && resolved.Quantity != Quantity.Length)
                continue;
            var scaled = value * (unit?.Factor ?? length);
            uncertainty = scaled > 0 && double.IsFinite(scaled) ? scaled : null;
        }
        return new(length, angle, uncertainty);
    }

    internal static double ReadPlacementLengthFactor(StepExchange exchange, ulong contextId)
    {
        var length = 1d;
        if (!exchange.Entities.TryGetValue(contextId, out var context) ||
            context.FindRecord("GLOBAL_UNIT_ASSIGNED_CONTEXT")?.Parameters.ElementAtOrDefault(0) is not StepParameter.List units)
            return length;

        foreach (var entry in units.Items)
            if (entry is StepParameter.Reference reference &&
                ReadTolerantUnit(exchange, reference.Id, 0) is (Quantity.Length, var factor))
                length = factor;
        return length;
    }

    private static (Quantity Quantity, double Factor)? ReadTolerantUnit(StepExchange exchange, ulong id, int depth)
    {
        if (depth > MaximumTolerantUnitConversionDepth || !exchange.Entities.TryGetValue(id, out var unit))
            return null;

        var kind = UnitQuantity(unit);
        if (unit.FindRecord("SI_UNIT") is { } si)
        {
            var prefix = PrefixScale((si.Parameters.ElementAtOrDefault(0) as StepParameter.Enumeration)?.Name) ?? 1;
            var factor = si.Parameters.ElementAtOrDefault(1) switch
            {
                StepParameter.Enumeration { Name: "METRE" } => prefix * 1000,
                StepParameter.Enumeration { Name: "RADIAN" } => prefix,
                _ => 1,
            };
            return (kind, factor);
        }

        if (unit.FindRecord("CONVERSION_BASED_UNIT") is not { } conversion)
            return (kind, 1);
        if (conversion.Parameters.ElementAtOrDefault(1) is not StepParameter.Reference measureId ||
            !exchange.Entities.TryGetValue(measureId.Id, out var measure) ||
            measure.Parameters.ElementAtOrDefault(0)?.AsNumber() is not double value ||
            measure.Parameters.ElementAtOrDefault(1) is not StepParameter.Reference baseUnit ||
            ReadTolerantUnit(exchange, baseUnit.Id, depth + 1) is not { Factor: var baseFactor })
            return null;

        var scaled = value * baseFactor;
        return scaled > 0 && double.IsFinite(scaled) ? (kind, scaled) : null;
    }

    private static IEnumerable<ulong> Assigned(StepEntity context, string component)
    {
        if (context.FindRecord(component) is not { } assignment)
            yield break;
        if (assignment.Parameters.ElementAtOrDefault(0) is not StepParameter.List items)
            throw new StepGeometryDataException(context.Id, $"Expected a list in {component}.");
        foreach (var item in items.Items)
            yield return Reference(context.Id, item);
    }

    private static (Quantity Quantity, double Factor) UnitFactor(StepExchange exchange, ulong id, int depth)
    {
        if (depth > 64)
            throw new StepGeometryDataException(id, "The unit conversion chain is nested too deeply.");
        var unit = Entity(exchange, id);
        var kind = UnitQuantity(unit);
        if (kind == Quantity.Other)
            return (kind, 1);
        if (unit.FindRecord("SI_UNIT") is { } si)
        {
            var prefix = (si.Parameters.ElementAtOrDefault(0) as StepParameter.Enumeration)?.Name;
            if (PrefixScale(prefix) is not double factor)
                throw new StepGeometryDataException(id, $"Unsupported STEP SI prefix '{prefix}'.");
            return (kind, kind == Quantity.Length ? factor * 1000 : factor);
        }
        if (unit.FindRecord("CONVERSION_BASED_UNIT") is not { } conversion)
            throw new StepGeometryDataException(id, "The assigned STEP unit has no supported definition.");
        var measure = Entity(exchange, Reference(id, conversion.Parameters.ElementAtOrDefault(1)));
        var values = measure.Records.Length == 1 ? measure.Parameters :
            measure.FindRecord("MEASURE_WITH_UNIT")?.Parameters ?? [];
        if (values.ElementAtOrDefault(0)?.AsNumber() is not double value)
            throw new StepGeometryDataException(measure.Id, "The conversion measure has no finite value.");
        var inherited = UnitFactor(exchange, Reference(measure.Id, values.ElementAtOrDefault(1)), depth + 1);
        if (inherited.Quantity != kind)
            throw new StepGeometryDataException(id, "The conversion unit measures another physical quantity.");
        return (kind, value * inherited.Factor);
    }

    private static StepEntity Entity(StepExchange exchange, ulong id) =>
        exchange.Entities.TryGetValue(id, out var entity) ? entity :
            throw new StepGeometryDataException(id, "The unit or context reference is missing.");

    private static ulong Reference(ulong id, StepParameter? parameter) =>
        parameter is StepParameter.Reference reference ? reference.Id :
            throw new StepGeometryDataException(id, "Expected a reference to a STEP unit or measure.");

    private static Quantity UnitQuantity(StepEntity unit) => unit.FindRecord("LENGTH_UNIT") is not null
        ? Quantity.Length
        : unit.FindRecord("PLANE_ANGLE_UNIT") is not null ? Quantity.Angle : Quantity.Other;

    internal static double? PrefixScale(string? prefix) => prefix switch
    {
        null => 1,
        "EXA" => 1e18,
        "PETA" => 1e15,
        "TERA" => 1e12,
        "GIGA" => 1e9,
        "MEGA" => 1e6,
        "KILO" => 1e3,
        "HECTO" => 1e2,
        "DECA" => 1e1,
        "DECI" => 1e-1,
        "CENTI" => 1e-2,
        "MILLI" => 1e-3,
        "MICRO" => 1e-6,
        "NANO" => 1e-9,
        "PICO" => 1e-12,
        "FEMTO" => 1e-15,
        "ATTO" => 1e-18,
        _ => null,
    };

    private enum Quantity { Other, Length, Angle }
}
