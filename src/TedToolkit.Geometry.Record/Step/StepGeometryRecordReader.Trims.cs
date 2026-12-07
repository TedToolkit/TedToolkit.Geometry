// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the trim definitions and parameter unit rules in solidcore-record/src/step/{geom,read}.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>An authored STEP trim selector in converted model or chart units.</summary>
public abstract record StepTrimRecord
{
    private StepTrimRecord() { }

    /// <summary>A Cartesian trim point.</summary>
    public sealed record Cartesian(Coordinate3 Point) : StepTrimRecord;

    /// <summary>A parameter on the basis curve.</summary>
    public sealed record Parameter(double Value) : StepTrimRecord;
}

/// <summary>The authored preference for choosing between Cartesian and parameter selectors.</summary>
public enum StepTrimSelectorPreference { Unspecified, Cartesian, Parameter }

/// <summary>A STEP curve trim before resolving its endpoint selectors against the basis curve.</summary>
/// <param name="BasisId">The referenced curve instance.</param>
/// <param name="Trim1">The authored first endpoint selectors in file order.</param>
/// <param name="Trim2">The authored second endpoint selectors in file order.</param>
/// <param name="SenseAgreement">True when the trimmed and basis curves have the same direction.</param>
/// <param name="Preference">The authored choice of selector kind.</param>
public sealed record StepTrimmedCurveRecord(ulong BasisId, ImmutableArray<StepTrimRecord> Trim1,
    ImmutableArray<StepTrimRecord> Trim2, bool SenseAgreement, StepTrimSelectorPreference Preference);

/// <summary>A STEP rectangular trim with converted parameter corners and the authored senses.</summary>
/// <param name="BasisId">The referenced surface instance.</param>
/// <param name="First">The authored first U and V bounds.</param>
/// <param name="Last">The authored second U and V bounds.</param>
/// <param name="USense">The sense agreement in U.</param>
/// <param name="VSense">The sense agreement in V.</param>
public sealed record StepRectangularTrimRecord(ulong BasisId, Coordinate2 First, Coordinate2 Last, bool USense, bool VSense);

public sealed partial class StepGeometryRecordReader
{
    internal const int MaxGeometryDepth = 12;

    /// <summary>Reads a STEP curve trim without choosing or projecting its endpoint selectors.</summary>
    /// <param name="id">A trimmed curve instance ID.</param>
    /// <param name="parameterUnits">The positive finite coordinate factors of a 2D chart, or null for model space.</param>
    /// <exception cref="StepGeometryDataException">The trim definition, references used for units, or values are invalid.</exception>
    public StepTrimmedCurveRecord ReadTrimmedCurve(ulong id, Coordinate2? parameterUnits = null)
    {
        var entity = Entity(id, "TRIMMED_CURVE");
        var basisId = ReferenceAt(entity, 1, "trimmed curve basis");
        var space = ReadSpace(parameterUnits);
        var factor = CurveParameterScale(basisId, 1);
        var first = ReadTrimSelections(entity, 2, space, factor);
        var last = ReadTrimSelections(entity, 3, space, factor);
        var preference = EnumName(entity.Parameters.ElementAtOrDefault(5)) switch
        {
            "CARTESIAN" => StepTrimSelectorPreference.Cartesian,
            "PARAMETER" => StepTrimSelectorPreference.Parameter,
            _ => StepTrimSelectorPreference.Unspecified,
        };
        return new(basisId, first, last, ReadSense(entity, 4), preference);
    }

    /// <summary>Reads a rectangular trim's parameter corners in the basis surface's converted units.</summary>
    /// <exception cref="StepGeometryDataException">The trim definition, references used for units, or values are invalid.</exception>
    public StepRectangularTrimRecord ReadRectangularTrim(ulong id)
    {
        var entity = Entity(id, "RECTANGULAR_TRIMMED_SURFACE");
        var basisId = ReferenceAt(entity, 1, "trimmed surface basis");
        var units = SurfaceParameterUnits(basisId, 1);
        return new(basisId,
            new(ReadScaled(entity, 2, units.X, "first U bound"), ReadScaled(entity, 4, units.Y, "first V bound")),
            new(ReadScaled(entity, 3, units.X, "last U bound"), ReadScaled(entity, 5, units.Y, "last V bound")),
            ReadSense(entity, 6), ReadSense(entity, 7));
    }

    /// <summary>Returns the factors that convert a STEP surface's U and V parameters from file units.</summary>
    /// <exception cref="StepGeometryDataException">A definition needed to determine the units is missing or nested too deeply.</exception>
    /// <exception cref="NotSupportedException">The surface kind has no supported parameter units.</exception>
    public Coordinate2 ReadSurfaceParameterUnits(ulong id) => SurfaceParameterUnits(id, 0);

    private Coordinate2 SurfaceParameterUnits(ulong id, int depth)
    {
        var entity = ChartEntity(id, depth);
        var angle = RadiansPerAngleUnit;
        var length = MillimetersPerLengthUnit;
        if (entity.FindRecord("B_SPLINE_SURFACE") is not null)
            return new(1, 1);
        return entity.Name switch
        {
            "PLANE" => new(length, length),
            "CYLINDRICAL_SURFACE" or "CONICAL_SURFACE" => new(angle, length),
            "SPHERICAL_SURFACE" or "TOROIDAL_SURFACE" or "DEGENERATE_TOROIDAL_SURFACE" => new(angle, angle),
            "B_SPLINE_SURFACE_WITH_KNOTS" or "BEZIER_SURFACE" or "UNIFORM_SURFACE" or "QUASI_UNIFORM_SURFACE" => new(1, 1),
            "SURFACE_OF_REVOLUTION" => new(angle, CurveParameterScale(ReferenceAt(entity, 1, "revolution profile"), depth + 1)),
            "SURFACE_OF_LINEAR_EXTRUSION" => new(CurveParameterScale(ReferenceAt(entity, 1, "extrusion profile"), depth + 1), 1),
            "OFFSET_SURFACE" or "RECTANGULAR_TRIMMED_SURFACE" =>
                SurfaceParameterUnits(ReferenceAt(entity, 1, "surface basis"), depth + 1),
            "SURFACE_REPLICA" => SurfaceParameterUnits(ReferenceAt(entity, 1, "surface replica parent"), depth + 1),
            _ => throw Unsupported(entity, "surface parameter units"),
        };
    }

    private double CurveParameterScale(ulong id, int depth)
    {
        var entity = ChartEntity(id, depth);
        return entity.Name switch
        {
            "CIRCLE" or "ELLIPSE" => RadiansPerAngleUnit,
            "TRIMMED_CURVE" or "OFFSET_CURVE_3D" or "CURVE_REPLICA" or
            "SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE" or "BOUNDED_SURFACE_CURVE" =>
                CurveParameterScale(ReferenceAt(entity, 1, "curve basis"), depth + 1),
            _ => 1,
        };
    }

    private StepEntity ChartEntity(ulong id, int depth)
    {
        if (depth > MaxGeometryDepth)
            throw new StepGeometryDataException(id, "The parameter chart definitions are nested too deeply.");
        return Entity(id);
    }

    private ImmutableArray<StepTrimRecord> ReadTrimSelections(StepEntity entity, int index, Space space, double factor)
    {
        var values = ReadList(entity.Id, entity.Parameters.ElementAtOrDefault(index), "trim selectors");
        if (values.Length is < 1 or > 2)
            throw new StepGeometryDataException(entity.Id, "A trim endpoint needs one or two selectors.");
        var result = ImmutableArray.CreateBuilder<StepTrimRecord>(values.Length);
        foreach (var value in values)
        {
            result.Add(value switch
            {
                StepParameter.Reference point => new StepTrimRecord.Cartesian(ReadPoint(point.Id, space)),
                StepParameter.Typed { Name: "PARAMETER_VALUE", Arguments: [var parameter, ..] } =>
                    ScaleParameter(entity.Id, parameter, factor),
                StepParameter.Real or StepParameter.Integer => ScaleParameter(entity.Id, value, factor),
                _ => throw new StepGeometryDataException(entity.Id, "A curve trim must be a point reference or a parameter."),
            });
        }
        return result.MoveToImmutable();
    }

    private static StepTrimRecord.Parameter ScaleParameter(ulong id, StepParameter parameter, double factor)
    {
        var scaled = ReadNumber(id, parameter) * factor;
        return double.IsFinite(scaled) ? new(scaled) :
            throw new StepGeometryDataException(id, "The scaled trim parameter is not finite.");
    }

    private static bool ReadSense(StepEntity entity, int index) =>
        entity.Parameters.ElementAtOrDefault(index)?.AsBoolean() ??
        throw new StepGeometryDataException(entity.Id, "Expected an explicit STEP orientation flag.");
}
