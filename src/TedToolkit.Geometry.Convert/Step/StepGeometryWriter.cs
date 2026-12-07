// Adapts GeomWriter in SolidCore's solidcore-step/src/write.rs. See NOTICE.

using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>Adds kernel geometry to a STEP Part 21 exchange.</summary>
/// <remarks>
/// Writes lengths in millimeters and angles in radians. The supplied exchange writer shares identical entity bodies.
/// </remarks>
public sealed partial class StepGeometryWriter
{
    private const double DefaultSurfaceTraceTolerance = 1e-5;
    private static readonly Text Unnamed = new("");
    private readonly StepPart21Writer _writer;

    /// <summary>Uses the supplied Part 21 writer to number and store geometry instances.</summary>
    /// <param name="writer">The destination exchange.</param>
    /// <exception cref="ArgumentNullException">The writer is null.</exception>
    public StepGeometryWriter(StepPart21Writer writer)
    {
        ArgumentNullException.ThrowIfNull(writer);
        _writer = writer;
    }

    /// <summary>Adds a three-dimensional Cartesian point.</summary>
    /// <param name="point">The finite location, in millimeters.</param>
    /// <returns>The STEP instance ID.</returns>
    /// <exception cref="ArgumentException">A coordinate is nonfinite.</exception>
    public ulong AddPoint(Point3d point) => AddPoint(point, planar: false);

    private ulong AddPoint(Point3d point, bool planar)
    {
        if (!point.IsFinite || (planar && point.Z != 0))
            throw new ArgumentException("The point must be finite and lie in its STEP coordinate space.", nameof(point));
        var coordinates = planar ? Reals([point.X, point.Y]) : Reals([point.X, point.Y, point.Z]);
        return _writer.AddShared("CARTESIAN_POINT", Unnamed, coordinates);
    }

    /// <summary>Adds a direction using the supplied direction ratios.</summary>
    /// <param name="direction">A finite nonzero vector.</param>
    /// <returns>The STEP instance ID.</returns>
    /// <exception cref="ArgumentException">The direction is zero or nonfinite.</exception>
    public ulong AddDirection(Vector3d direction) => AddDirection(direction, planar: false);

    private ulong AddDirection(Vector3d direction, bool planar)
    {
        if (!direction.IsFinite || direction == default || (planar && direction.Z != 0))
            throw new ArgumentException("The direction must be finite and nonzero in its STEP coordinate space.", nameof(direction));
        var ratios = planar ? Reals([direction.X, direction.Y]) : Reals([direction.X, direction.Y, direction.Z]);
        return _writer.AddShared("DIRECTION", Unnamed, ratios);
    }

    /// <summary>Adds an axis-two placement with the frame's origin, Z axis, and X reference direction.</summary>
    /// <param name="frame">The placement frame.</param>
    /// <returns>The STEP instance ID.</returns>
    public ulong AddFrame(Frame3d frame) => AddFrame(frame, planar: false);

    private ulong AddFrame(Frame3d frame, bool planar)
    {
        var origin = AddPoint(frame.Origin, planar);
        var x = AddDirection(frame.XAxis, planar);
        if (planar)
            return _writer.AddShared("AXIS2_PLACEMENT_2D", Unnamed, new Reference(origin), new Reference(x));
        var z = AddDirection(frame.ZAxis);
        return _writer.AddShared("AXIS2_PLACEMENT_3D", Unnamed, new Reference(origin), new Reference(z), new Reference(x));
    }

    /// <summary>Adds an axis-one placement with the line's origin and direction.</summary>
    /// <param name="axis">A line whose finite nonzero direction sets the axis orientation.</param>
    /// <returns>The STEP instance ID.</returns>
    /// <exception cref="ArgumentException">The direction is degenerate or any coordinate is nonfinite.</exception>
    public ulong AddAxis(Line3d axis)
    {
        if (!axis.Direction.TryNormalizeDirection(out var direction))
            throw new ArgumentException("The STEP axis needs a finite nonzero direction.", nameof(axis));
        return _writer.AddShared("AXIS1_PLACEMENT", Unnamed, new Reference(AddPoint(axis.Origin)), new Reference(AddDirection(direction)));
    }

    /// <summary>Adds a spatial line, segment, conic, polyline, spline, trim, offset, replica or surface-associated curve.</summary>
    /// <param name="curve">The curve in kernel coordinates.</param>
    /// <returns>The STEP instance ID.</returns>
    /// <remarks>
    /// An open conic is written in its native parameters. Limit it with a trim or edge when a finite interval is required.
    /// A curve on a surface is fitted as a spatial spline with a sampled tolerance of 1e-5 millimeters.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The curve has invalid spatial data.</exception>
    /// <exception cref="NotSupportedException">The curve kind or its control net has no supported STEP representation.</exception>
    /// <exception cref="ArithmeticException">A curve on a surface could not be fitted within its sampled tolerance.</exception>
    public ulong AddCurve(ICurve3d curve) => AddCurve(curve, 0);

    private ulong AddCurve(ICurve3d curve, int depth, bool planar = false)
    {
        ArgumentNullException.ThrowIfNull(curve);
        CheckGeometryDepth(depth);
        return curve switch
        {
            Line3d line => AddLine(line, planar),
            LineSegment3d segment => AddSegment(segment, depth, planar),
            Circle3d { Radius: > 0 } circle => AddPlaced("CIRCLE", circle.Frame, planar, circle.Radius),
            Ellipse3d { XRadius: > 0, YRadius: > 0 } ellipse => AddPlaced("ELLIPSE", ellipse.Frame, planar, ellipse.XRadius, ellipse.YRadius),
            Hyperbola3d { SemiAxis: > 0, SemiImaginaryAxis: > 0 } hyperbola =>
                AddPlaced("HYPERBOLA", hyperbola.Frame, planar, hyperbola.SemiAxis, hyperbola.SemiImaginaryAxis),
            Parabola3d { FocalDistance: > 0 } parabola => AddPlaced("PARABOLA", parabola.Frame, planar, parabola.FocalDistance),
            Polyline3d polyline => _writer.AddShared("POLYLINE", Unnamed, ControlRefs(polyline.Points, planar)),
            BSplineCurve spline => AddSplineCurve(spline.Degree, spline.ControlPoints, spline.Knots, spline.Weights, planar),
            HomogeneousBSplineCurve homogeneous => AddHomogeneousCurve(homogeneous, planar),
            CurveOnSurface trace when !planar => AddCurve(FitSurfaceTrace(trace, new(trace.DomainStart, trace.DomainEnd), 0), depth),
            StepTrimmedCurve trim => AddTrimmedCurve(trim, depth, planar),
            StepOffsetCurve offset when !planar => AddCurveOffset(AddCurve(offset.Basis, depth + 1), offset.ReferenceDirection,
                offset.Distance, offset.SelfIntersects),
            OffsetCurve3d offset when !planar => AddKernelCurveOffset(offset, depth),
            StepSurfaceCurve associated when !planar => AddSurfaceCurve(associated, depth),
            StepCurveReplica replica when !planar => AddCurveReplica(replica.Parent, replica.Transform, depth, replica.UniformScale),
            _ => throw new NotSupportedException($"The curve {curve.GetType().Name} has no supported STEP representation."),
        };
    }

    private static ICurve3d FitSurfaceTrace(CurveOnSurface trace, ParameterInterval interval, double edgeTolerance)
    {
        if (trace.TryExtractExactIsoparametricCurve(interval, out var exact))
            return exact;
        var tolerance = edgeTolerance > 0 ? edgeTolerance : DefaultSurfaceTraceTolerance;
        var fit = trace.ApproximateAsSpline(tolerance, [interval.Min, interval.Max], new(MatchParameterization: true));
        if (fit.MaximumSampledDeviation > tolerance)
            throw new ArithmeticException("The STEP curve on a surface exceeds its sampled fitting tolerance.");
        return fit.Curve;
    }

    /// <summary>Adds an analytic, spline, swept, rectangular-trimmed or offset surface.</summary>
    /// <param name="surface">The support in kernel coordinates.</param>
    /// <returns>The STEP instance ID.</returns>
    /// <remarks>Use the overload with a parameter map when writing coordinates tied to the source UV chart.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">The surface or its profile has invalid spatial data.</exception>
    /// <exception cref="NotSupportedException">The surface or profile has no supported STEP representation.</exception>
    public ulong AddSurface(ISurface3d surface) => AddSurface(surface, out _);

    /// <summary>Adds a surface and reports how to express its original UV coordinates in STEP.</summary>
    /// <param name="surface">The surface in kernel coordinates.</param>
    /// <param name="parameterMap">The map from the source chart to the written chart.</param>
    /// <returns>The STEP instance ID.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">The surface has invalid spatial data.</exception>
    /// <exception cref="NotSupportedException">The surface or profile has no supported STEP representation.</exception>
    public ulong AddSurface(ISurface3d surface, out StepSurfaceParameterMap parameterMap) => AddSurface(surface, 0, out parameterMap);

    private ulong AddSurface(ISurface3d surface, int depth, out StepSurfaceParameterMap parameterMap)
    {
        ArgumentNullException.ThrowIfNull(surface);
        CheckGeometryDepth(depth);
        parameterMap = StepSurfaceParameterMap.Identity;
        return surface switch
        {
            PlanarSurface3d plane => AddPlane(plane, out parameterMap),
            CylinderSurface3d cylinder => AddPlaced("CYLINDRICAL_SURFACE", cylinder.Frame, cylinder.Radius),
            ConeSurface3d cone when StepGeometryReader.IsStepConeHalfAngle(cone.HalfAngleRadians) =>
                AddPlaced("CONICAL_SURFACE", cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereSurface3d sphere => AddPlaced("SPHERICAL_SURFACE", sphere.Frame, sphere.Radius),
            TorusSurface3d torus => AddRingTorus(torus, depth),
            ToroidalSurface3d { SelectOuter: { } outer } torus => _writer.AddShared("DEGENERATE_TOROIDAL_SURFACE", Unnamed,
                new Reference(AddFrame(torus.Frame)), new Real(torus.MajorRadius), new Real(torus.MinorRadius), Flag(outer)),
            ToroidalSurface3d torus => AddPlaced("TOROIDAL_SURFACE", torus.Frame, torus.MajorRadius, torus.MinorRadius),
            BSplineSurface spline => AddSplineSurface(spline.DegreeU, spline.DegreeV, spline.ControlPoints, spline.KnotsU, spline.KnotsV, spline.Weights),
            HomogeneousBSplineSurface homogeneous => AddHomogeneousSurface(homogeneous),
            PlacedRevolutionSurface3d revolution => AddPlacedRevolution(revolution, depth, out parameterMap),
            LinearExtrusionSurface3d extrusion => _writer.AddShared("SURFACE_OF_LINEAR_EXTRUSION", Unnamed,
                new Reference(AddCurve(extrusion.Profile, depth + 1)), new Reference(AddVector(extrusion.TranslationPerUnit))),
            StepRectangularTrimmedSurface rectangle => AddRectangularTrim(rectangle, depth, out parameterMap),
            StepOffsetSurface offset => AddSurfaceOffset(offset.Basis, offset.Distance, offset.SelfIntersects, depth, out parameterMap),
            OffsetSurface3d offset => AddSurfaceOffset(offset.Basis, offset.Distance, null, depth, out parameterMap),
            _ => throw new NotSupportedException($"The surface {surface.GetType().Name} has no supported STEP representation."),
        };
    }

    private ulong AddLine(Line3d line, bool planar)
    {
        var (unit, magnitude) = VectorData(line.Direction);
        var point = AddPoint(line.Origin, planar);
        return _writer.AddShared("LINE", Unnamed, new Reference(point), new Reference(AddVector(unit, magnitude, planar)));
    }

    private ulong AddSegment(LineSegment3d segment, int depth, bool planar)
    {
        var line = AddCurve(new Line3d(segment.Start, segment.End.OffsetFrom(segment.Start)), depth + 1, planar);
        return AddTrimmedCurve(line, new([ParameterValue(0)]), new([ParameterValue(1)]), true, StepTrimPreference.Parameter);
    }

    private ulong AddPlane(PlanarSurface3d plane, out StepSurfaceParameterMap parameterMap)
    {
        if (!plane.AxisU.TryNormalizeDirection(out var x) || !plane.AxisV.TryNormalizeDirection(out var tangent) ||
            !Frame3d.TryCreateFromStep(plane.Origin, x.Cross(tangent), x, out var frame))
            throw new ArgumentException("The plane axes cannot define a STEP frame.", nameof(plane));
        parameterMap = new(new(plane.AxisU.Dot(frame.XAxis), 0), new(plane.AxisV.Dot(frame.XAxis), plane.AxisV.Dot(frame.YAxis)));
        return AddPlaced("PLANE", frame);
    }

    private ulong AddRingTorus(TorusSurface3d torus, int depth)
    {
        var frame = torus.Frame;
        if (torus.TubeStartRadians == 0)
            return AddPlaced("TOROIDAL_SURFACE", frame, torus.MajorRadius, torus.MinorRadius);

        // A revolution preserves the authored tube phase in V, while TOROIDAL_SURFACE fixes V = 0.
        var (sine, cosine) = Math.SinCos(torus.TubeStartRadians);
        var x = frame.XAxis.Scale(cosine).Add(frame.ZAxis.Scale(sine));
        var y = frame.XAxis.Scale(-sine).Add(frame.ZAxis.Scale(cosine));
        if (!Frame3d.TryCreate(frame.Origin.Along(frame.XAxis, torus.MajorRadius), x, y, out var profileFrame))
            throw new ArgumentException("The torus profile cannot define a STEP placement.", nameof(torus));
        return AddRevolution(new Circle3d(profileFrame, torus.MinorRadius), new(frame.Origin, frame.ZAxis), depth);
    }

    private ulong AddRevolution(ICurve3d profile, Line3d axis, int depth) => _writer.AddShared("SURFACE_OF_REVOLUTION", Unnamed,
        new Reference(AddCurve(profile, depth + 1)), new Reference(AddAxis(axis)));

    private ulong AddPlaced(string name, Frame3d frame, params ReadOnlySpan<double> measurements) =>
        AddPlaced(name, frame, planar: false, measurements);

    private ulong AddPlaced(string name, Frame3d frame, bool planar, params ReadOnlySpan<double> measurements)
    {
        var parameters = new StepParameter[measurements.Length + 2];
        parameters[0] = Unnamed;
        parameters[1] = new Reference(AddFrame(frame, planar));
        for (var i = 0; i < measurements.Length; i++)
            parameters[i + 2] = new Real(measurements[i]);
        return _writer.AddShared(name, parameters);
    }

    private ulong AddVector(Vector3d vector)
    {
        var (direction, magnitude) = VectorData(vector);
        return AddVector(direction, magnitude);
    }

    private ulong AddVector(Vector3d direction, double magnitude, bool planar = false) =>
        _writer.AddShared("VECTOR", Unnamed, new Reference(AddDirection(direction, planar)), new Real(magnitude));

    private static (Vector3d Direction, double Magnitude) VectorData(Vector3d vector)
    {
        var magnitude = vector.Length;
        if (!vector.TryNormalizeDirection(out var direction) || !(magnitude > 0 && double.IsFinite(magnitude)))
            throw new ArgumentException("The STEP vector needs a finite positive magnitude.", nameof(vector));
        return (direction, magnitude);
    }

    private static Enumeration Flag(bool value) => new(value ? "T" : "F");

    private static void CheckGeometryDepth(int depth)
    {
        if (depth > StepGeometryReader.MaxGeometryDepth)
            throw new NotSupportedException("The STEP geometry definitions are nested too deeply.");
    }
}
