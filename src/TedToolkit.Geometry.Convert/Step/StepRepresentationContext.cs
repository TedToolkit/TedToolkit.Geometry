// Adapts SolidCore's solidcore-step/src/units.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>The physical quantity associated with a STEP unit.</summary>
public enum StepUnitKind
{
    /// <summary>A length unit convertible to millimeters.</summary>
    Length,
    /// <summary>A plane angle unit convertible to radians.</summary>
    PlaneAngle,
    /// <summary>A unit of another quantity.</summary>
    Other,
}

/// <summary>The scale factors and distance uncertainty of a STEP representation.</summary>
/// <param name="MillimetersPerLengthUnit">The number of millimeters in one file length unit.</param>
/// <param name="RadiansPerAngleUnit">The number of radians in one file angle unit.</param>
/// <param name="DistanceUncertaintyMillimeters">The positive distance uncertainty in millimeters, when supplied.</param>
public sealed record StepRepresentationContext(double MillimetersPerLengthUnit = 1, double RadiansPerAngleUnit = 1,
    double? DistanceUncertaintyMillimeters = null)
{
    /// <summary>Resolves the units and distance uncertainty assigned to a representation context.</summary>
    /// <param name="exchange">The exchange containing the context and unit definitions.</param>
    /// <param name="contextId">The context instance ID.</param>
    /// <returns>The last usable length and plane angle scales, with millimeters and radians as defaults.</returns>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    public static StepRepresentationContext Read(StepExchange exchange, ulong contextId)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        if (!exchange.Entities.TryGetValue(contextId, out var context))
            return new();

        var length = 1d;
        var angle = 1d;
        foreach (var unit in References(context, "GLOBAL_UNIT_ASSIGNED_CONTEXT"))
        {
            switch (ResolveUnit(exchange, unit.Id, 0))
            {
                case (StepUnitKind.Length, var factor) when factor > 0 && double.IsFinite(factor):
                    length = factor;
                    break;
                case (StepUnitKind.PlaneAngle, var factor) when factor > 0 && double.IsFinite(factor):
                    angle = factor;
                    break;
            }
        }

        double? uncertainty = null;
        foreach (var reference in References(context, "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT"))
        {
            if (!exchange.Entities.TryGetValue(reference.Id, out var measure) ||
                measure.Parameters.ElementAtOrDefault(0)?.AsNumber() is not double value)
                continue;
            var unit = measure.Parameters.ElementAtOrDefault(1) is StepParameter.Reference referenceUnit
                ? ResolveUnit(exchange, referenceUnit.Id, 0)
                : null;
            if (unit is { Kind: not StepUnitKind.Length })
                continue;
            var millimeters = value * (unit?.Factor ?? length);
            uncertainty = millimeters > 0 && double.IsFinite(millimeters) ? millimeters : null;
        }
        return new(length, angle, uncertainty);
    }

    /// <summary>Resolves a unit to millimeters, radians or a unitless factor for other quantities.</summary>
    /// <param name="exchange">The exchange containing the unit.</param>
    /// <param name="id">The unit instance ID.</param>
    /// <returns>The unit kind and factor, or null for an unresolved conversion.</returns>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    public static (StepUnitKind Kind, double Factor)? ReadUnit(StepExchange exchange, ulong id)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        return ResolveUnit(exchange, id, 0);
    }

    private static (StepUnitKind Kind, double Factor)? ResolveUnit(StepExchange exchange, ulong id, int depth)
    {
        if (depth > 4 || !exchange.Entities.TryGetValue(id, out var unit))
            return null;
        var kind = unit.FindRecord("LENGTH_UNIT") is not null ? StepUnitKind.Length
            : unit.FindRecord("PLANE_ANGLE_UNIT") is not null ? StepUnitKind.PlaneAngle : StepUnitKind.Other;
        if (unit.FindRecord("SI_UNIT") is { Parameters: var si })
        {
            var prefix = StepFileUnitReader.PrefixScale((si.ElementAtOrDefault(0) as StepParameter.Enumeration)?.Name) ?? 1;
            var factor = si.ElementAtOrDefault(1) switch
            {
                StepParameter.Enumeration { Name: "METRE" } => prefix * 1000,
                StepParameter.Enumeration { Name: "RADIAN" } => prefix,
                _ => 1,
            };
            return (kind, factor);
        }
        if (unit.FindRecord("CONVERSION_BASED_UNIT") is not { Parameters: var conversion })
            return (kind, 1);
        if (conversion.ElementAtOrDefault(1) is not StepParameter.Reference measureId ||
            !exchange.Entities.TryGetValue(measureId.Id, out var measure) ||
            measure.Parameters.ElementAtOrDefault(0)?.AsNumber() is not double value ||
            measure.Parameters.ElementAtOrDefault(1) is not StepParameter.Reference baseUnit ||
            ResolveUnit(exchange, baseUnit.Id, depth + 1) is not { Factor: var baseFactor })
            return null;
        var scaled = value * baseFactor;
        return scaled > 0 && double.IsFinite(scaled) ? (kind, scaled) : null;
    }

    private static IEnumerable<StepParameter.Reference> References(StepEntity entity, string name) =>
        entity.FindRecord(name) is { Parameters: ImmutableArray<StepParameter> parameters } &&
        parameters.ElementAtOrDefault(0) is StepParameter.List list
            ? list.Items.OfType<StepParameter.Reference>() : [];

}
