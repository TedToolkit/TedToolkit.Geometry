// Adapts periodic evaluation of a closed spline in SolidCore's eval/spline.rs and eval/uv.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Evaluates a tensor-product spline with periodic parameters on each detected closed axis.</summary>
/// <remarks>Closedness is inferred from clamped knots and matching endpoint control rows, including weights.</remarks>
public sealed partial class PeriodicSplineSurface3d : ISurface3d
{
    /// <summary>Creates a periodic evaluator over a Cartesian control net.</summary>
    /// <param name="spline">The immutable source spline.</param>
    public PeriodicSplineSurface3d(BSplineSurface spline)
    {
        ArgumentNullException.ThrowIfNull(spline);
        Spline = spline;
        DomainU = new(spline.DomainU.Start, spline.DomainU.End);
        DomainV = new(spline.DomainV.Start, spline.DomainV.End);
        (IsPeriodicU, IsPeriodicV) = SplineClosure.GetClosedAxes(spline);
    }

    private PeriodicSplineSurface3d(PeriodicSplineSurface3d source, bool periodicU, bool periodicV, bool continueOpenAxes)
    {
        Spline = source.Spline;
        DomainU = source.DomainU;
        DomainV = source.DomainV;
        IsPeriodicU = periodicU;
        IsPeriodicV = periodicV;
        ContinuesOpenAxes = continueOpenAxes;
    }

    /// <summary>Creates a periodic evaluator over a homogeneous control net.</summary>
    /// <param name="spline">The immutable source spline, which may have signed weights.</param>
    public PeriodicSplineSurface3d(HomogeneousBSplineSurface spline)
    {
        ArgumentNullException.ThrowIfNull(spline);
        Spline = spline;
        DomainU = new(spline.DomainU.Start, spline.DomainU.End);
        DomainV = new(spline.DomainV.Start, spline.DomainV.End);
        (IsPeriodicU, IsPeriodicV) = SplineClosure.GetClosedAxes(spline);
    }

    /// <summary>Gets the spline evaluated in its bounded active parameter intervals.</summary>
    public ISurface3d Spline { get; }

    /// <summary>Gets the active U interval.</summary>
    public ParameterInterval DomainU { get; }

    /// <summary>Gets the active V interval.</summary>
    public ParameterInterval DomainV { get; }

    /// <summary>Gets whether parameters along U wrap.</summary>
    public bool IsPeriodicU { get; }

    /// <summary>Gets whether parameters along V wrap.</summary>
    public bool IsPeriodicV { get; }

    /// <summary>Gets whether open axes continue their endpoint spans for position and first partials.</summary>
    public bool ContinuesOpenAxes { get; }

    /// <summary>Uses the supplied periodic axes on the same spline and retains the open-axis evaluation mode.</summary>
    /// <param name="periodicU">Whether U wraps by the length of its active interval.</param>
    /// <param name="periodicV">Whether V wraps by the length of its active interval.</param>
    /// <remarks>Use authored closure information when inference is unsuitable. The caller supplies the seam correspondence.</remarks>
    public PeriodicSplineSurface3d WithPeriodicAxes(bool periodicU, bool periodicV) =>
        new(this, periodicU, periodicV, ContinuesOpenAxes);

    /// <summary>Chooses whether to continue the endpoint span when evaluating beyond an open axis.</summary>
    /// <param name="enabled">True to continue the first or last span for positions and first partials.</param>
    /// <remarks>Higher partials stay on the knot range. In this mode they snap parameters just beyond an endpoint to that endpoint.</remarks>
    public PeriodicSplineSurface3d WithBoundaryContinuation(bool enabled = true) =>
        new(this, IsPeriodicU, IsPeriodicV, enabled);

    /// <summary>Moves a finite parameter pair into its active intervals along the closed axes.</summary>
    /// <param name="u">The authored U parameter.</param>
    /// <param name="v">The authored V parameter.</param>
    /// <returns>The parameters after wrapping. An open axis keeps its supplied parameter.</returns>
    /// <remarks>An endpoint and values just beyond it to rounding precision stay at that endpoint.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    public Point2d WrapParameters(double u, double v)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        return new(IsPeriodicU ? PeriodicParameterMath.WrapInto(u, DomainU) : u,
            IsPeriodicV ? PeriodicParameterMath.WrapInto(v, DomainV) : v);
    }

    /// <summary>Evaluates the position after wrapping any closed axis into its active interval.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite, or continuation is disabled and the parameter is outside an open axis.</exception>
    /// <exception cref="ArithmeticException">The point cannot be projected into finite coordinates.</exception>
    public Point3d Evaluate(double u, double v)
    {
        var point = WrapParameters(u, v);
        if (ContinuesOpenAxes && IsOutside(point))
            return ContinueBoundary(point, includeDerivatives: false).Point;
        return Spline.Evaluate(point.X, point.Y);
    }

    /// <summary>Evaluates the position and first partials in the original parameter units.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite, or continuation is disabled and the parameter is outside an open axis.</exception>
    /// <exception cref="ArithmeticException">The point or a derivative cannot be projected into finite coordinates.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        var point = WrapParameters(u, v);
        if (ContinuesOpenAxes && IsOutside(point))
            return ContinueBoundary(point, includeDerivatives: true);
        return Spline.EvaluateWithDerivatives(point.X, point.Y);
    }

    internal (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateFirstPartialsFromControlDifferences(Point2d point) =>
        ContinueBoundary(WrapParameters(point.X, point.Y), includeDerivatives: true);

    internal SurfaceDerivatives3d EvaluateSecondPartials(Point2d parameters)
    {
        var point = WrapParameters(parameters.X, parameters.Y);
        return ContinuesOpenAxes && IsOutside(point)
            ? CertifiedSplinePartials.ContinueBoundaryJet(ControlNet, point, 2, SplineKnotSide.Right, SplineKnotSide.Right)
            : SurfaceDifferentials.EvaluateJet(Spline, point);
    }

    /// <inheritdoc cref="HomogeneousBSplineSurface.EvaluateDerivatives"/>
    /// <remarks>Continuation evaluates orders zero and one on the endpoint span. Higher partials are evaluated on the active knot range, with endpoint snapping for out-of-range rounding.</remarks>
    public Point3d EvaluateDerivatives(double u, double v, int maxTotalOrder, Span<Vector3d> derivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (maxTotalOrder is < 0 or > CertifiedSplinePartials.Order)
            throw new ArgumentOutOfRangeException(nameof(maxTotalOrder));
        var point = WrapParameters(u, v);
        if (ContinuesOpenAxes && IsOutside(point))
        {
            if (maxTotalOrder <= 1)
                return EvaluateContinuedPartials(point, maxTotalOrder, derivatives, sideU, sideV);
            point = new(SnapToKnotRange(point.X, DomainU, nameof(u)), SnapToKnotRange(point.Y, DomainV, nameof(v)));
        }
        return Spline is BSplineSurface spline
            ? spline.EvaluateDerivatives(point.X, point.Y, maxTotalOrder, derivatives, sideU, sideV)
            : ((HomogeneousBSplineSurface)Spline).EvaluateDerivatives(point.X, point.Y, maxTotalOrder, derivatives, sideU, sideV);
    }

    /// <inheritdoc cref="BSplineSurface.TryClassifyCollapsedIsocurves"/>
    /// <remarks>The parameters wrap on closed axes before classification.</remarks>
    public bool TryClassifyCollapsedIsocurves(double u, double v, out SurfaceSingularDirections directions, double reach = 0,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        var point = WrapParameters(u, v);
        return Spline is BSplineSurface spline
            ? spline.TryClassifyCollapsedIsocurves(point.X, point.Y, out directions, reach, sideU, sideV)
            : ((HomogeneousBSplineSurface)Spline).TryClassifyCollapsedIsocurves(point.X, point.Y, out directions, reach, sideU, sideV);
    }

    /// <summary>Classifies the isocurves at a parameter pair that may lie just beyond the active knot range.</summary>
    /// <param name="u">A finite U parameter. A closed U axis wraps.</param>
    /// <param name="v">A finite V parameter. A closed V axis wraps.</param>
    /// <param name="directions">The axes whose isocurves are classified as collapsed, or none when the query fails.</param>
    /// <param name="reach">A finite nonnegative model-space tolerance for classification, including any movement onto the knot range.</param>
    /// <returns>True when the query can be decided within its reach.</returns>
    /// <remarks>Parameters past endpoint rounding consume part of the reach. A variable-weight end strip can continue along one axis
    /// when its denominator can be certified positive throughout the extrapolation. Twice the movement bound must stay strictly below the reach.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or reach is invalid.</exception>
    public bool TryClassifyCollapsedIsocurvesNear(double u, double v, out SurfaceSingularDirections directions, double reach = 0)
    {
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        var point = WrapParameters(u, v);
        return CertifiedSplinePartials.TryClassifyNear(ControlNet, point, reach, out directions);
    }

    /// <inheritdoc cref="BSplineSurface.TryEvaluateNormalAlong"/>
    /// <remarks>The parameters wrap on closed axes before choosing the derivative span and classifying a pole.</remarks>
    public bool TryEvaluateNormalAlong(double u, double v, Vector2d direction, out Vector3d normal, out int order, double reach = 0)
    {
        var point = WrapParameters(u, v);
        return Spline is BSplineSurface spline
            ? spline.TryEvaluateNormalAlong(point.X, point.Y, direction, out normal, out order, reach)
            : ((HomogeneousBSplineSurface)Spline).TryEvaluateNormalAlong(point.X, point.Y, direction, out normal, out order, reach);
    }

    private bool IsOutside(Point2d point) => !DomainU.Contains(point.X) || !DomainV.Contains(point.Y);

    private Point3d EvaluateContinuedPartials(Point2d point, int order, Span<Vector3d> derivatives,
        SplineKnotSide sideU, SplineKnotSide sideV)
    {
        if (sideU is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideU));
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
        if (order == 1 && derivatives.Length < 2)
            throw new ArgumentException("The destination does not hold both first partials.", nameof(derivatives));
        var (value, du, dv) = ContinueBoundary(point, order == 1, sideU, sideV);
        if (order == 1)
        {
            derivatives[0] = dv;
            derivatives[1] = du;
        }
        return value;
    }

    private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) ContinueBoundary(Point2d point, bool includeDerivatives,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
        => CertifiedSplinePartials.ContinueBoundary(ControlNet, point, includeDerivatives, sideU, sideV);

    private CertifiedSplinePartials.Net ControlNet => Spline is BSplineSurface spline
        ? new(spline) : new((HomogeneousBSplineSurface)Spline);

    private static double SnapToKnotRange(double parameter, ParameterInterval domain, string parameterName)
    {
        var allowance = CertifiedSplinePartials.BoundaryRoundingMargin(domain);
        if (parameter < domain.Min - allowance || parameter > domain.Max + allowance)
            throw new ArgumentOutOfRangeException(parameterName, "Higher partials require a parameter on the knot range.");
        return domain.Clamp(parameter);
    }
}
