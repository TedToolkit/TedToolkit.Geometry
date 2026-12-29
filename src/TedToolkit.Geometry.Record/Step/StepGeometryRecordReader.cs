// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the authored coordinates and analytic entity reader in solidcore-record/src/step/read.rs.

using System.Collections.Concurrent;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>Reports malformed or missing geometry data in a parsed STEP exchange.</summary>
public sealed class StepGeometryDataException : FormatException
{
    internal StepGeometryDataException(ulong entityId, string detail)
        : base($"STEP instance #{entityId}. {detail}") => (EntityId, Detail) = (entityId, detail);

    /// <summary>The entity ID involved in the failure.</summary>
    public ulong EntityId { get; }

    /// <summary>The reason without the entity ID prefix.</summary>
    public string Detail { get; }
}

/// <summary>Reads authored STEP geometry data without computing kernel frames or evaluators.</summary>
public sealed partial class StepGeometryRecordReader
{
    private const double CoordinateLimit = 1e9;
    private readonly StepExchange _exchange;
    private readonly ConcurrentDictionary<(ulong Id, Coordinate2? ParameterUnits), StepAnalyticCurveRecord> _curves = new();
    private readonly ConcurrentDictionary<ulong, StepAnalyticSurfaceRecord> _surfaces = new();

    /// <summary>Creates a reader with the unit factors of one representation context.</summary>
    /// <param name="exchange">The parsed Part 21 exchange.</param>
    /// <param name="millimetersPerLengthUnit">The positive finite conversion for lengths.</param>
    /// <param name="radiansPerAngleUnit">The positive finite conversion for angles.</param>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A unit factor is invalid.</exception>
    public StepGeometryRecordReader(StepExchange exchange, double millimetersPerLengthUnit = 1, double radiansPerAngleUnit = 1)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        ValidateFactor(millimetersPerLengthUnit, nameof(millimetersPerLengthUnit));
        ValidateFactor(radiansPerAngleUnit, nameof(radiansPerAngleUnit));
        _exchange = exchange;
        MillimetersPerLengthUnit = millimetersPerLengthUnit;
        RadiansPerAngleUnit = radiansPerAngleUnit;
    }

    /// <summary>The factor applied to model-space lengths.</summary>
    public double MillimetersPerLengthUnit { get; }

    /// <summary>The factor applied to angles.</summary>
    public double RadiansPerAngleUnit { get; }

    /// <summary>Reads a model point in millimeters, or a 2D point converted componentwise by the supplied unit factors.</summary>
    /// <param name="id">A Cartesian point instance ID.</param>
    /// <param name="parameterUnits">The positive finite factors of the two parameter dimensions, or null for model space.</param>
    /// <exception cref="StepGeometryDataException">The entity or a coordinate is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A parameter unit factor is invalid.</exception>
    public Coordinate3 ReadPoint(ulong id, Coordinate2? parameterUnits = null) => ReadPoint(id, ReadSpace(parameterUnits));

    /// <summary>Reads the nonzero ratios of a model-space direction.</summary>
    public Coordinate3 ReadDirection(ulong id) => ReadRatios(id, 3, new(1, 1, 1));

    /// <summary>Reads a model vector or a 2D parameter vector, retaining its original orientation and magnitude.</summary>
    /// <param name="id">A vector instance ID.</param>
    /// <param name="parameterUnits">The positive finite factors of the two parameter dimensions, or null for model space.</param>
    /// <exception cref="StepGeometryDataException">The entity, orientation or magnitude is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A parameter unit factor is invalid.</exception>
    public StepVectorRecord ReadVector(ulong id, Coordinate2? parameterUnits = null) => ReadVector(id, ReadSpace(parameterUnits));

    /// <summary>Reads an axis-two placement, preserving missing axes and the supplied direction ratios.</summary>
    /// <param name="id">An axis-two placement instance ID.</param>
    /// <param name="parameterUnits">The positive finite factors of a 2D chart, or null for a placement in model space.</param>
    /// <remarks>A 2D chart scales the origin and reference direction componentwise.</remarks>
    /// <exception cref="StepGeometryDataException">The entity, origin or direction ratios are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A parameter unit factor is invalid.</exception>
    public StepPlacementRecord ReadPlacement(ulong id, Coordinate2? parameterUnits = null)
    {
        var entity = Entity(id);
        var space = ReadSpace(parameterUnits);
        if (parameterUnits is null && entity.Name == "AXIS2_PLACEMENT_2D")
            space = space with { Dimension = 2 };
        return ReadPlacement(id, space);
    }

    /// <summary>Reads an axis-one placement without supplying a default direction.</summary>
    public StepAxisRecord ReadAxis(ulong id)
    {
        var entity = Entity(id, "AXIS1_PLACEMENT");
        return new(ReadPoint(ReferenceAt(entity, 1, "axis location")), OptionalRatios(entity, 2, ReadSpace(null)));
    }

    /// <summary>Reads an analytic curve in model space or with the supplied 2D parameter units.</summary>
    /// <param name="id">An analytic curve instance ID.</param>
    /// <param name="parameterUnits">The positive finite factors of a 2D chart, or null for model space.</param>
    /// <remarks>Repeated reads of the same instance and units return the shared immutable definition.</remarks>
    /// <exception cref="StepGeometryDataException">The entity or its referenced geometry is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve is outside the analytic types, or is a conic with unequal chart factors.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A parameter unit factor is invalid.</exception>
    public StepAnalyticCurveRecord ReadAnalyticCurve(ulong id, Coordinate2? parameterUnits = null) =>
        _curves.GetOrAdd((id, parameterUnits), static (key, reader) => reader.ReadCurveCore(key.Id,
            reader.ReadSpace(key.ParameterUnits)), this);

    /// <summary>Reads an analytic surface with its original placement and converted lengths and angles.</summary>
    public StepAnalyticSurfaceRecord ReadAnalyticSurface(ulong id) =>
        _surfaces.GetOrAdd(id, static (key, reader) => reader.ReadSurfaceCore(key), this);

    private StepAnalyticCurveRecord ReadCurveCore(ulong id, Space space)
    {
        var entity = Entity(id);
        if (entity.Name == "LINE")
            return new StepAnalyticCurveRecord.Line(ReadPoint(ReferenceAt(entity, 1, "line point"), space),
                ReadVector(ReferenceAt(entity, 2, "line vector"), space));
        if (entity.Name is not ("CIRCLE" or "ELLIPSE" or "HYPERBOLA" or "PARABOLA"))
            throw Unsupported(entity, "analytic curve");
        if (space.PointScale.X != space.PointScale.Y)
            throw new NotSupportedException($"STEP instance #{id} defines a conic in a mixed-unit parameter chart.");

        var frame = ReadPlacement(ReferenceAt(entity, 1, "conic placement"), space);
        var first = ReadScaled(entity, 2, space.PointScale.X, "conic length");
        if (entity.Name == "PARABOLA")
            return first != 0 ? new StepAnalyticCurveRecord.Parabola(frame, first) :
                throw new StepGeometryDataException(id, "The parabola requires a nonzero focal distance.");

        var length = RequirePositive(entity, first, "conic length");
        if (entity.Name == "CIRCLE")
            return new StepAnalyticCurveRecord.Circle(frame, length);
        var second = RequirePositive(entity, ReadScaled(entity, 3, space.PointScale.X, "second semiaxis"), "second semiaxis");
        return entity.Name == "ELLIPSE"
            ? new StepAnalyticCurveRecord.Ellipse(frame, length, second)
            : new StepAnalyticCurveRecord.Hyperbola(frame, length, second);
    }

    private StepAnalyticSurfaceRecord ReadSurfaceCore(ulong id)
    {
        var entity = Entity(id);
        if (entity.Name is not ("PLANE" or "CYLINDRICAL_SURFACE" or "CONICAL_SURFACE" or "SPHERICAL_SURFACE" or
            "TOROIDAL_SURFACE" or "DEGENERATE_TOROIDAL_SURFACE"))
            throw Unsupported(entity, "analytic surface");
        var frame = ReadPlacement(ReferenceAt(entity, 1, "surface placement"), ReadSpace(null));
        if (entity.Name == "PLANE")
            return new StepAnalyticSurfaceRecord.Plane(frame);
        var radius = ReadScaled(entity, 2, MillimetersPerLengthUnit, "radius");
        switch (entity.Name)
        {
            case "CYLINDRICAL_SURFACE":
                return new StepAnalyticSurfaceRecord.Cylinder(frame, RequirePositive(entity, radius, "cylinder radius"));
            case "SPHERICAL_SURFACE":
                return new StepAnalyticSurfaceRecord.Sphere(frame, RequirePositive(entity, radius, "sphere radius"));
            case "CONICAL_SURFACE":
                var angle = ReadScaled(entity, 3, RadiansPerAngleUnit, "half angle");
                if (radius < 0 || !(Math.Abs(angle) < Math.PI / 2 - 1e-12))
                    throw new StepGeometryDataException(id, "The cone requires a nonnegative radius and a half angle strictly between -90 and 90 degrees.");
                return new StepAnalyticSurfaceRecord.Cone(frame, radius, angle);
            default:
                var minor = RequirePositive(entity, ReadScaled(entity, 3, MillimetersPerLengthUnit, "minor radius"), "minor radius");
                bool? outer = entity.Name == "DEGENERATE_TOROIDAL_SURFACE"
                    ? entity.Parameters.ElementAtOrDefault(4)?.AsBoolean() ??
                      throw new StepGeometryDataException(id, "Expected a logical selection of the outer region.")
                    : null;
                return new StepAnalyticSurfaceRecord.Torus(frame, radius, minor, outer);
        }
    }

    private Coordinate3 ReadPoint(ulong id, Space space) =>
        Scale(id, ReadComponents(Entity(id, "CARTESIAN_POINT"), space.Dimension), space.PointScale);

    private StepVectorRecord ReadVector(ulong id, Space space)
    {
        var entity = Entity(id, "VECTOR");
        var direction = ReadRatios(ReferenceAt(entity, 1, "vector orientation"), space.Dimension, new(1, 1, 1));
        var magnitude = RequirePositive(entity, ReadNumber(id, entity.Parameters.ElementAtOrDefault(2)), "vector magnitude");
        return new(direction, magnitude, space.PointScale);
    }

    private StepPlacementRecord ReadPlacement(ulong id, Space space)
    {
        var entity = Entity(id, space.Dimension == 2 ? "AXIS2_PLACEMENT_2D" : "AXIS2_PLACEMENT_3D");
        var origin = ReadPoint(ReferenceAt(entity, 1, "placement location"), space);
        return space.Dimension == 2
            ? new(origin, null, OptionalRatios(entity, 2, space))
            : new(origin, OptionalRatios(entity, 2, space), OptionalRatios(entity, 3, space));
    }

    private Coordinate3? OptionalRatios(StepEntity entity, int index, Space space) =>
        entity.Parameters.ElementAtOrDefault(index) is StepParameter.Reference reference
            ? ReadRatios(reference.Id, space.Dimension, space.DirectionScale) : null;

    private Coordinate3 ReadRatios(ulong id, int dimension, Coordinate3 factors)
    {
        var ratios = Scale(id, ReadComponents(Entity(id, "DIRECTION"), dimension), factors);
        if (ratios == default)
            throw new StepGeometryDataException(id, "The direction ratios are all zero.");
        return ratios;
    }

    private static Coordinate3 ReadComponents(StepEntity entity, int dimension)
    {
        if (entity.Parameters.ElementAtOrDefault(1) is not StepParameter.List list || list.Items.Length < 1 || list.Items.Length > dimension)
            throw new StepGeometryDataException(entity.Id, $"Expected one to {dimension} coordinate values.");
        return new(ReadNumber(entity.Id, list.Items[0]), Read(1), Read(2));

        double Read(int index) => index < list.Items.Length ? ReadNumber(entity.Id, list.Items[index]) : 0;
    }

    private Space ReadSpace(Coordinate2? units)
    {
        if (units is not { } scale)
            return new(3, new(MillimetersPerLengthUnit, MillimetersPerLengthUnit, MillimetersPerLengthUnit), new(1, 1, 1));
        ValidateFactor(scale.X, nameof(units));
        ValidateFactor(scale.Y, nameof(units));
        var factors = new Coordinate3(scale.X, scale.Y, 1);
        return new(2, factors, factors);
    }

    private static void ValidateFactor(double factor, string name)
    {
        if (!(factor > 0 && double.IsFinite(factor)))
            throw new ArgumentOutOfRangeException(name, "The unit factor must be positive and finite.");
    }

    private static Coordinate3 Scale(ulong id, Coordinate3 value, Coordinate3 scale)
    {
        var result = new Coordinate3(value.X * scale.X, value.Y * scale.Y, value.Z * scale.Z);
        return result.IsFinite ? result : throw new StepGeometryDataException(id, "The scaled coordinates are not finite.");
    }

    internal static bool IsConeHalfAngle(double angle) => Math.Abs(angle) is > 1e-12 and < Math.PI / 2 - 1e-12;

    private static double ReadScaled(StepEntity entity, int at, double scale, string role)
    {
        var value = ReadNumber(entity.Id, entity.Parameters.ElementAtOrDefault(at)) * scale;
        return double.IsFinite(value) ? value : throw new StepGeometryDataException(entity.Id, $"The scaled {role} is not finite.");
    }

    private static double RequirePositive(StepEntity entity, double value, string role) =>
        value > 0 ? value : throw new StepGeometryDataException(entity.Id, $"The {role} must be positive.");

    private static double ReadNumber(ulong id, StepParameter? parameter) =>
        parameter?.AsNumber() is double value && Math.Abs(value) < CoordinateLimit ? value :
            throw new StepGeometryDataException(id, $"Expected a finite number with magnitude below {CoordinateLimit:R}.");

    private static ulong ReferenceAt(StepEntity entity, int index, string role) =>
        Reference(entity.Id, entity.Parameters.ElementAtOrDefault(index), role);

    private static ulong Reference(ulong id, StepParameter? parameter, string role) =>
        parameter is StepParameter.Reference reference ? reference.Id :
            throw new StepGeometryDataException(id, $"Expected a reference for the {role}.");

    private StepEntity Entity(ulong id, string? name = null)
    {
        if (!_exchange.Entities.TryGetValue(id, out var entity))
            throw new StepGeometryDataException(id, "The referenced entity is missing.");
        if (name is not null && entity.Name != name)
            throw new StepGeometryDataException(id, $"Expected {name}, found '{entity.Name}'.");
        return entity;
    }

    private static NotSupportedException Unsupported(StepEntity entity, string role) =>
        new($"STEP instance #{entity.Id} has unsupported {role} kind '{entity.Name}'.");

    private readonly record struct Space(int Dimension, Coordinate3 PointScale, Coordinate3 DirectionScale);
}
