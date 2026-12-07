using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>The STEP type of a curve associated with one or more surfaces.</summary>
public enum StepSurfaceCurveKind
{
    /// <summary>A general surface curve.</summary>
    Surface,
    /// <summary>Two parameter curves on different sides of a surface seam.</summary>
    Seam,
    /// <summary>A curve shared by intersecting surfaces.</summary>
    Intersection,
    /// <summary>A bounded surface curve.</summary>
    BoundedSurface,
}

/// <summary>The author's preferred representation of a STEP surface curve.</summary>
public enum StepCurveRepresentation
{
    /// <summary>The spatial curve.</summary>
    Curve3d,
    /// <summary>The first associated parameter curve.</summary>
    FirstParameterCurve,
    /// <summary>The second associated parameter curve.</summary>
    SecondParameterCurve,
}

/// <summary>A surface referenced by an associated geometry item.</summary>
public class StepSurfaceAssociation
{
    internal StepSurfaceAssociation(ulong surfaceId, ISurface3d surface)
    {
        SurfaceId = surfaceId;
        Surface = surface;
    }

    /// <summary>The surface's STEP instance ID.</summary>
    public ulong SurfaceId { get; }
    /// <summary>The surface supplying the parameter chart.</summary>
    public ISurface3d Surface { get; }
}

/// <summary>A STEP curve evaluated in the normalized chart of its associated surface.</summary>
public sealed class StepParameterCurve : StepSurfaceAssociation, ICurve2d
{
    private readonly ICurve3d _planar;

    internal StepParameterCurve(ulong surfaceId, ISurface3d surface, ICurve3d planar) : base(surfaceId, surface) =>
        _planar = planar;

    /// <inheritdoc />
    public double DomainStart => _planar.DomainStart;
    /// <inheritdoc />
    public double DomainEnd => _planar.DomainEnd;

    /// <inheritdoc />
    public Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = _planar.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    /// <inheritdoc />
    public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var jet = _planar.EvaluateJet(parameter, side);
        return (new(jet.Position.X, jet.Position.Y), new(jet.FirstDerivative.X, jet.FirstDerivative.Y));
    }

    internal ICurve3d EmbeddedCurve => _planar;

    /// <summary>Evaluates the model-space point by lifting the UV coordinates onto the associated surface.</summary>
    public Point3d EvaluateOnSurface(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var uv = Evaluate(parameter, side);
        return Surface.Evaluate(uv.X, uv.Y);
    }

    /// <summary>Writes an exact portable trim on a finite subinterval.</summary>
    /// <param name="interval">The positive-width part of the parameter curve to use.</param>
    /// <returns>The spline in the same UV coordinates and curve parameters.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval is invalid or outside the curve domain.</exception>
    /// <exception cref="NotSupportedException">The curve kind has no exact spline in its original parameterization.</exception>
    /// <exception cref="ArithmeticException">The control net cannot be represented at double precision.</exception>
    public UvCurveRecord ToSplineRecord(ParameterInterval interval) => WriteSpline(GetSpline(interval));

    internal BSplineCurve GetSpline(ParameterInterval interval)
    {
        if (!(_planar.DomainStart <= interval.Min && interval.Max <= _planar.DomainEnd &&
            interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return BoundSpline(_planar, interval);
    }

    internal static UvCurveRecord WriteSpline(BSplineCurve spline)
    {
        var controls = spline.ControlPoints;
        if (spline.Weights.IsEmpty)
        {
            var points = ImmutableArray.CreateBuilder<Coordinate2>(controls.Length);
            foreach (var point in controls)
                points.Add(new(point.X, point.Y));
            return new SplineCurve2dRecord(spline.Degree, points.MoveToImmutable(), [.. spline.Knots]);
        }

        var homogeneous = spline.ToHomogeneousCurve().ControlPoints;
        var weighted = ImmutableArray.CreateBuilder<HomogeneousCoordinate2>(homogeneous.Length);
        foreach (var point in homogeneous)
            weighted.Add(new(new(point.Numerator.X, point.Numerator.Y), point.Weight));
        return new HomogeneousSplineCurve2dRecord(spline.Degree, weighted.MoveToImmutable(), [.. spline.Knots]);
    }

    private static BSplineCurve BoundSpline(ICurve3d curve, ParameterInterval interval)
    {
        switch (curve)
        {
            case BSplineCurve spline:
                return spline.Extract(interval);
            case Polyline3d polyline:
                return polyline.ToBSplineCurve().Extract(interval);
            case Parabola3d parabola:
                return parabola.WithDomain(interval).ToBSplineCurve();
            case Line3d line:
                var start = line.Evaluate(interval.Min);
                var end = line.Evaluate(interval.Max);
                if (!start.IsFinite || !end.IsFinite)
                    throw new ArithmeticException("The bounded parameter line exceeds the finite range.");
                return new(1, [start, end], [interval.Min, interval.Min, interval.Max, interval.Max]);
            case StepTrimmedCurve { SenseAgreement: true } trim:
                return BoundSpline(trim.Basis, interval);
            case StepTrimmedCurve trim:
                var mapped = new ParameterInterval(trim.MapParameter(interval.Max), trim.MapParameter(interval.Min));
                return BoundSpline(trim.Basis, mapped).Reverse().Reparameterize(interval);
            default:
                throw new NotSupportedException("An exact spline trim requires a line, polyline, parabola or spline parameter curve.");
        }
    }
}

/// <summary>A spatial STEP curve with its associated surface geometry in file order.</summary>
public sealed class StepSurfaceCurve : ICurve3d
{
    internal StepSurfaceCurve(ICurve3d spatialCurve, StepSurfaceCurveKind kind,
        StepCurveRepresentation preferredRepresentation, ImmutableArray<StepSurfaceAssociation> associations)
    {
        SpatialCurve = spatialCurve;
        Kind = kind;
        PreferredRepresentation = preferredRepresentation;
        Associations = associations;
    }

    /// <summary>The three-dimensional evaluator used by this curve.</summary>
    public ICurve3d SpatialCurve { get; }
    /// <summary>The specific STEP surface curve type.</summary>
    public StepSurfaceCurveKind Kind { get; }
    /// <summary>The preferred representation as declared by the file.</summary>
    public StepCurveRepresentation PreferredRepresentation { get; }
    /// <summary>The direct surfaces and parameter curves in association order.</summary>
    public ImmutableArray<StepSurfaceAssociation> Associations { get; }
    /// <inheritdoc />
    public double DomainStart => SpatialCurve.DomainStart;
    /// <inheritdoc />
    public double DomainEnd => SpatialCurve.DomainEnd;
    /// <inheritdoc />
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) => SpatialCurve.Evaluate(parameter, side);
    /// <inheritdoc />
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) => SpatialCurve.EvaluateJet(parameter, side);
}
