// Converts authored STEP analytic records to the kernel geometry types. See NOTICE.

using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>Reports an invalid or missing geometry instance in a parsed STEP exchange.</summary>
public sealed class StepGeometryException : FormatException
{
    internal StepGeometryException(ulong entityId, string message, Exception? innerException = null)
        : base($"STEP instance #{entityId}. {message}", innerException) => EntityId = entityId;

    /// <summary>The ID of the instance involved in the failure.</summary>
    public ulong EntityId { get; }
}

/// <summary>Reads STEP geometric entities into the existing kernel types.</summary>
public sealed partial class StepGeometryReader
{
    private const double CoordinateLimit = 1e9;
    private static readonly Vector3d UnitZ = new(0, 0, 1);
    private readonly StepExchange _exchange;
    private readonly StepGeometryRecordReader _geometryRecords;
    private readonly Lazy<Dictionary<ulong, List<ulong>>> _protectedEdgeEnds;

    /// <summary>Creates a geometry reader for the units of a representation context.</summary>
    /// <param name="exchange">An already parsed Part 21 exchange.</param>
    /// <param name="representationContextId">The context instance ID, or null for millimeters and radians.</param>
    /// <remarks>Geometry uses a distance tolerance of 0.001 mm when the context states no uncertainty.</remarks>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    public StepGeometryReader(StepExchange exchange, ulong? representationContextId = null)
        : this(exchange, ResolveContext(exchange, representationContextId), protectedEdgeEnds: null) { }

    private StepGeometryReader(StepExchange exchange, StepRepresentationContext context,
        Lazy<Dictionary<ulong, List<ulong>>>? protectedEdgeEnds)
    {
        _exchange = exchange;
        Context = context;
        _protectedEdgeEnds = protectedEdgeEnds ?? new(ReadProtectedEdgeEnds);
        _geometryRecords = new(exchange, context.MillimetersPerLengthUnit, context.RadiansPerAngleUnit);
    }

    private static StepRepresentationContext ResolveContext(StepExchange exchange, ulong? id)
    {
        ArgumentNullException.ThrowIfNull(exchange);
        return id is ulong contextId ? StepRepresentationContext.Read(exchange, contextId) : new();
    }

    /// <summary>The unit factors used to read the geometry.</summary>
    public StepRepresentationContext Context { get; }

    // solidcore-step/src/topology.rs::tolerance defaults a missing uncertainty before fitting geometry.
    private double DistanceToleranceMillimeters => Context.DistanceUncertaintyMillimeters ?? DefaultImportTolerance;

    /// <summary>Reads a Cartesian point in millimeters, padding missing coordinates with zero.</summary>
    /// <exception cref="StepGeometryException">The point definition or a coordinate is invalid.</exception>
    public Point3d ReadPoint(ulong id) => ReadPoint(id, 3);

    /// <summary>Reads a direction as a dimensionless unit vector.</summary>
    /// <exception cref="StepGeometryException">The direction definition is invalid or degenerate.</exception>
    public Vector3d ReadDirection(ulong id) => BuildDirection(id, ReadData(() => _geometryRecords.ReadDirection(id)));

    /// <summary>Reads an axis placement, embedding two-dimensional placements in the XY plane.</summary>
    /// <exception cref="StepGeometryException">The placement or its referenced geometry is invalid.</exception>
    public Frame3d ReadFrame(ulong id) => BuildFrame(id, ReadData(() => _geometryRecords.ReadPlacement(id)));

    /// <summary>Reads an axis-one placement as a line with unit parameter speed.</summary>
    /// <exception cref="StepGeometryException">The placement or its referenced geometry is invalid.</exception>
    public Line3d ReadAxis(ulong id) => BuildAxis(id, ReadData(() => _geometryRecords.ReadAxis(id)));

    private static Line3d BuildAxis(ulong id, StepAxisRecord axis) =>
        new(CoordinateConversion.Read(axis.Origin), axis.Direction is { } direction ? BuildDirection(id, direction) : UnitZ);

    /// <summary>Reads a named analytic curve into its kernel representation.</summary>
    /// <param name="id">A line, circle, ellipse, parabola, or hyperbola instance ID.</param>
    /// <param name="openConicInterval">The optional finite kernel interval for a parabola or a hyperbola.</param>
    /// <returns>The curve in millimeters, with circular and elliptic parameters in radians.</returns>
    /// <exception cref="StepGeometryException">The curve or its referenced geometry is invalid.</exception>
    /// <exception cref="NotSupportedException">The instance is an unsupported curve kind.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The open conic interval is invalid.</exception>
    public ICurve3d ReadAnalyticCurve(ulong id, ParameterInterval? openConicInterval = null) =>
        ReadAnalyticCurve(RequireEntity(id), openConicInterval);

    private ICurve3d ReadAnalyticCurve(StepEntity entity, ParameterInterval? openConicInterval, Vector2d? chartScale = null)
    {
        var id = entity.Id;
        var curve = ReadData(() => _geometryRecords.ReadAnalyticCurve(id, ParameterUnits(chartScale)));
        Frame3d Frame(StepPlacementRecord placement) => BuildFrame(id, placement, chartScale.HasValue);

        return curve switch
        {
            StepAnalyticCurveRecord.Line line => new Line3d(CoordinateConversion.Read(line.Origin), BuildVector(id, line.Vector, chartScale.HasValue)),
            StepAnalyticCurveRecord.Circle circle => new Circle3d(Frame(circle.Placement), circle.Radius),
            StepAnalyticCurveRecord.Ellipse ellipse => new Ellipse3d(Frame(ellipse.Placement), ellipse.FirstSemiaxis, ellipse.SecondSemiaxis),
            StepAnalyticCurveRecord.Parabola parabola => BuildParabola(id, Frame(parabola.Placement), parabola.FocalDistance, openConicInterval),
            StepAnalyticCurveRecord.Hyperbola hyperbola => new Hyperbola3d(Frame(hyperbola.Placement), hyperbola.Semiaxis,
                hyperbola.ImaginarySemiaxis, openConicInterval),
            _ => throw new NotSupportedException(),
        };
    }

    private static Parabola3d BuildParabola(ulong id, Frame3d frame, double focalDistance, ParameterInterval? interval)
    {
        if (focalDistance < 0 &&
            !Frame3d.TryReadOrthonormalAxes(frame.Origin, frame.XAxis.Scale(-1), frame.YAxis.Scale(-1), out frame))
            throw new StepGeometryException(id, "The parabola's reflected axes are invalid.");
        return new(frame, Math.Abs(focalDistance), interval);
    }

    /// <summary>Reads a plane, cylinder, cone, sphere, or toroidal surface from a STEP exchange.</summary>
    /// <param name="id">The surface instance ID.</param>
    /// <returns>The kernel surface, with length parameters in millimeters and angular parameters in radians.</returns>
    /// <exception cref="StepGeometryException">The surface or its referenced geometry is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface kind has no supported analytic evaluator.</exception>
    public ISurface3d ReadAnalyticSurface(ulong id)
    {
        var surface = ReadData(() => _geometryRecords.ReadAnalyticSurface(id));
        var frame = BuildFrame(id, surface.Placement);
        return surface switch
        {
            StepAnalyticSurfaceRecord.Plane => new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis),
            StepAnalyticSurfaceRecord.Cylinder cylinder => new CylinderSurface3d(frame, cylinder.Radius),
            StepAnalyticSurfaceRecord.Cone cone => ConeSurface3d.FromStep(frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            StepAnalyticSurfaceRecord.Sphere sphere => new SphereSurface3d(frame, sphere.Radius),
            StepAnalyticSurfaceRecord.Torus { SelectOuter: null } torus when torus.MinorRadius < torus.MajorRadius =>
                new TorusSurface3d(frame, torus.MajorRadius, torus.MinorRadius),
            StepAnalyticSurfaceRecord.Torus torus => new ToroidalSurface3d(frame, torus.MajorRadius, torus.MinorRadius, torus.SelectOuter),
            _ => throw new NotSupportedException(),
        };
    }

    internal static bool IsStepConeHalfAngle(double angle) => StepGeometryRecordReader.IsConeHalfAngle(angle);

    private Point3d ReadPoint(ulong id, int dimension)
    {
        Coordinate2? units = dimension == 2 ? new(Context.MillimetersPerLengthUnit, Context.MillimetersPerLengthUnit) : null;
        return CoordinateConversion.Read(ReadData(() => _geometryRecords.ReadPoint(id, units)));
    }

    private static Vector3d BuildVector(ulong id, StepVectorRecord record, bool parameterSpace)
    {
        var direction = BuildDirection(id, record.Orientation);
        var vector = parameterSpace ? direction.Scale(record.Magnitude) : direction.Scale(record.Magnitude * record.Scale.X);
        if (parameterSpace)
            vector = new(vector.X * record.Scale.X, vector.Y * record.Scale.Y, 0);
        if (!vector.IsFinite || vector == default)
            throw new StepGeometryException(id, "The scaled vector must be finite and nonzero.");
        return vector;
    }

    private static Vector3d BuildDirection(ulong id, Coordinate3 ratios, double minimumLength = 1e-12)
    {
        var vector = CoordinateConversion.ReadVector(ratios);
        if (!(vector.Length > minimumLength) || !vector.TryNormalizeDirection(out var direction))
            throw new StepGeometryException(id, "The direction is degenerate.");
        return direction;
    }

    private static Frame3d BuildFrame(ulong id, StepPlacementRecord placement, bool parameterSpace = false)
    {
        var origin = CoordinateConversion.Read(placement.Origin);
        var z = placement.Axis is { } axis ? BuildDirection(id, axis) : UnitZ;
        var x = placement.ReferenceDirection is { } ratios ? BuildDirection(id, ratios, parameterSpace ? 0 : 1e-12) : default;
        x = x.Subtract(z.Scale(z.Dot(x)));
        if (!(x.Length > 1e-9))
        {
            var seed = Math.Abs(z.X) < .9 ? new Vector3d(1, 0, 0) : new(0, 1, 0);
            x = seed.Subtract(z.Scale(z.Dot(seed)));
        }
        if (!x.TryNormalizeDirection(out var unitX) ||
            !Frame3d.TryReadOrthonormalAxes(origin, unitX, z.Cross(unitX), out var frame))
            throw new StepGeometryException(id, "The placement could not form an orthonormal frame.");
        return frame;
    }

    private Vector3d? DirectionAt(StepEntity entity, int index) =>
        entity.Parameters.ElementAtOrDefault(index) is StepParameter.Reference reference ? ReadDirection(reference.Id) : null;

    private static Coordinate2? ParameterUnits(Vector2d? units) => units is { } scale ? new(scale.X, scale.Y) : null;

    private static T ReadData<T>(Func<T> read)
    {
        try
        {
            return read();
        }
        catch (StepGeometryDataException exception)
        {
            throw new StepGeometryException(exception.EntityId, exception.Detail, exception);
        }
    }

    private static Vector3d ReadComponents(StepEntity entity, int dimension)
    {
        if (entity.Parameters.ElementAtOrDefault(1) is not StepParameter.List list ||
            list.Items.Length is 0 || list.Items.Length > dimension)
            throw new StepGeometryException(entity.Id, $"Expected one to {dimension} coordinate values.");
        return new(ReadFiniteNumber(entity.Id, list.Items[0]), ReadComponent(1), ReadComponent(2));

        double ReadComponent(int index) => index < list.Items.Length ? ReadFiniteNumber(entity.Id, list.Items[index]) : 0d;
    }

    private static double ReadFiniteNumber(ulong id, StepParameter? parameter)
    {
        if (parameter?.AsNumber() is not double value || !(Math.Abs(value) < CoordinateLimit))
            throw new StepGeometryException(id, $"Expected a finite number with magnitude below {CoordinateLimit:R}.");
        return value;
    }

    private static ulong ReferenceAt(StepEntity entity, int index, string role) =>
        Reference(entity.Id, entity.Parameters.ElementAtOrDefault(index), role);

    private static ulong Reference(ulong id, StepParameter? parameter, string role) =>
        parameter is StepParameter.Reference reference ? reference.Id :
            throw new StepGeometryException(id, $"Expected a reference for the {role}.");

    private StepEntity RequireEntity(ulong id, string? name = null)
    {
        if (!_exchange.Entities.TryGetValue(id, out var entity))
            throw new StepGeometryException(id, "The referenced entity is missing.");
        if (name is not null && entity.Name != name)
            throw new StepGeometryException(id, $"Expected {name}, found '{entity.Name}'.");
        return entity;
    }
}
