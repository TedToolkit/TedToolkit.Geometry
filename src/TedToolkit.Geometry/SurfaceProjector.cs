// Adapts the sampling and damped refinement in SolidCore's eval/uv.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a projected point and its coordinates on a surface.</summary>
/// <param name="Parameters">The selected U and V parameters.</param>
/// <param name="Point">The evaluated point.</param>
/// <param name="Distance">The model-space distance from the target.</param>
public readonly record struct SurfaceProjection(Point2d Parameters, Point3d Point, double Distance);

/// <summary>Projects spatial points onto one parameterized surface.</summary>
/// <remarks>Numerical surfaces share an immutable starting grid across projections.</remarks>
public sealed partial class SurfaceProjector
{
    private const int MaxGridSize = 1 << 14;
    private const int MaxStarts = 32;
    private static readonly double[] LineKnots = [0, 0, 1, 1];
    private static readonly ParameterInterval FullTurn = new(0, Math.Tau);
    private readonly ISurface3d _surface;
    private readonly Domain _domain;
    private readonly Domain? _evaluationDomain;
    private readonly Lazy<Seed[]>? _grid;

    /// <summary>Creates a projector for an immutable surface.</summary>
    /// <param name="surface">An analytic surface, tensor-product spline, or placed revolution.</param>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="NotSupportedException">The surface type supplies no supported projection domain.</exception>
    public SurfaceProjector(ISurface3d surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        _surface = surface is PeriodicSplineSurface3d periodicSurface ? periodicSurface.Spline : surface;
        switch (surface)
        {
            case PeriodicSplineSurface3d wrapped:
                _domain = new(wrapped.DomainU, wrapped.DomainV, wrapped.IsPeriodicU, wrapped.IsPeriodicV);
                break;
            case BSplineSurface spline:
                _domain = new(spline.DomainU, spline.DomainV, SplineClosure.GetClosedAxes(spline));
                break;
            case HomogeneousBSplineSurface spline:
                _domain = new(spline.DomainU, spline.DomainV, SplineClosure.GetClosedAxes(spline));
                break;
            case PlacedRevolutionSurface3d revolution:
                var profile = revolution.ProfileDomain;
                var periodic = revolution.ProfilePeriod.HasValue;
                _domain = revolution.ProfileParameterFirst
                    ? new(profile, FullTurn, periodic, true)
                    : new(FullTurn, profile, true, periodic);
                break;
            case PlanarSurface3d or CylinderSurface3d or ConeSurface3d or SphereSurface3d or TorusSurface3d or ToroidalSurface3d:
                return;
            default:
                throw new NotSupportedException($"Cannot project onto {surface.GetType().Name}.");
        }
        _grid = new(CreateGrid);
    }

    internal SurfaceProjector(ISurface3d surface, Bounds2d bounds,
        ParameterInterval? periodU, ParameterInterval? periodV)
    {
        _surface = surface;
        _domain = new(bounds.U, bounds.V,
            periodU is { } u && bounds.U.Length >= u.Length,
            periodV is { } v && bounds.V.Length >= v.Length);
        _evaluationDomain = new(periodU ?? bounds.U, periodV ?? bounds.V, periodU.HasValue, periodV.HasValue);
        _grid = new(CreateGrid);
    }

    /// <summary>Finds parameters whose evaluated point lies within the given distance of the target.</summary>
    /// <param name="target">The finite spatial point.</param>
    /// <param name="projection">The projection on success, or the default value on failure.</param>
    /// <param name="maximumDistance">The nonnegative model-space distance limit. Positive infinity accepts any finite distance.</param>
    /// <param name="hint">Optional starting parameters. At an analytic pole, a hint supplies the free angle.</param>
    /// <returns>True when a finite projection satisfies the distance limit.</returns>
    /// <remarks>Numerical parameters are returned in the active interval. The search can return the branch selected by the hint.</remarks>
    /// <exception cref="ArgumentException">The target or hint is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance limit is negative or NaN.</exception>
    public bool TryProject(Point3d target, out SurfaceProjection projection,
        double maximumDistance = double.PositiveInfinity, Point2d? hint = null)
    {
        if (!target.IsFinite)
            throw new ArgumentException("The target must be finite.", nameof(target));
        if (hint is { } start && !IsFinite(start))
            throw new ArgumentException("The parameter hint must be finite.", nameof(hint));
        if (!(maximumDistance >= 0))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));

        projection = default;
        if (_grid is null)
        {
            if (!TryProjectAnalytic(target, hint, out var analytic) || analytic.Distance > maximumDistance)
                return false;
            projection = analytic;
            return true;
        }

        var best = new SurfaceProjection(default, default, double.PositiveInfinity);
        if (hint is { } seed && TryRefine(target, seed, out best) && best.Distance <= maximumDistance)
        {
            projection = best;
            return true;
        }

        foreach (var item in _grid.Value.OrderBy(seed => seed.Point.OffsetFrom(target).Length).Take(MaxStarts))
        {
            if (TryRefine(target, item.Parameters, out var candidate) && candidate.Distance < best.Distance)
                best = candidate;
            if (double.IsFinite(maximumDistance) && best.Distance <= maximumDistance)
                break;
        }

        if (!double.IsFinite(best.Distance) || best.Distance > maximumDistance)
            return false;
        projection = best;
        return true;
    }

    /// <summary>Lifts the supplied parameters to the nearest periodic copy of a reference pair.</summary>
    /// <param name="parameters">The finite coordinates to lift.</param>
    /// <param name="reference">The finite coordinates near which to place the copy.</param>
    /// <returns>Equivalent coordinates. Open axes keep their original values.</returns>
    /// <remarks>At an exact half-period tie the copy is chosen in the direction of the reference.
    /// A lifted parameter can lie outside the surface's active rectangle.</remarks>
    /// <exception cref="ArgumentException">Either pair contains a nonfinite coordinate.</exception>
    /// <exception cref="ArithmeticException">The lifted coordinates exceed double precision.</exception>
    public Point2d LiftParametersNear(Point2d parameters, Point2d reference)
    {
        if (!IsFinite(parameters))
            throw new ArgumentException("The parameters must be finite.", nameof(parameters));
        if (!IsFinite(reference))
            throw new ArgumentException("The reference parameters must be finite.", nameof(reference));

        var (periodU, periodV) = _grid is not null
            ? (_domain.PeriodicU ? _domain.U.Length : 0, _domain.PeriodicV ? _domain.V.Length : 0)
            : _surface switch
            {
                TorusSurface3d or ToroidalSurface3d => (Math.Tau, Math.Tau),
                CylinderSurface3d or ConeSurface3d or SphereSurface3d => (Math.Tau, 0d),
                _ => (0d, 0d),
            };
        Point2d result = new(NearestCopy(parameters.X, reference.X, periodU), NearestCopy(parameters.Y, reference.Y, periodV));
        return IsFinite(result) ? result : throw new ArithmeticException("The lifted parameters exceed double precision.");
    }

    private static double NearestCopy(double parameter, double hint, double period) =>
        period > 0 ? parameter + Math.Round((hint - parameter) / period, MidpointRounding.AwayFromZero) * period : parameter;

    internal bool TryRefine(Point3d target, Point2d start, out SurfaceProjection projection)
    {
        var uv = _domain.Clamp(start);
        if (!TryEvaluate(target, uv, out projection, out var su, out var sv))
            return false;

        var damping = 1e-6;
        for (var i = 0; i < 60; i++)
        {
            if (!TryStep(su, sv, target.OffsetFrom(projection.Point), damping, out var step))
                break;
            var next = _domain.Clamp(uv.Along(step, 1));
            if (!TryEvaluate(target, next, out var candidate, out var nu, out var nv))
                break;
            if (candidate.Distance > projection.Distance)
            {
                damping *= 10;
                if (damping > 1e8)
                    break;
                continue;
            }

            var movement = Math.Abs(next.X - uv.X) + Math.Abs(next.Y - uv.Y);
            (uv, projection, su, sv) = (next, candidate, nu, nv);
            damping = Math.Max(1e-12, damping * .1);
            if (movement <= 1e-15 * (1 + Math.Abs(uv.X) + Math.Abs(uv.Y)))
                break;
        }
        return true;
    }

    internal static bool TryStep(Vector3d su, Vector3d sv, Vector3d offset, double damping, out Vector2d step)
    {
        step = default;
        var scale = Math.Max(su.MaximumMagnitude, sv.MaximumMagnitude);
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;
        var u = su.Divide(scale);
        var v = sv.Divide(scale);
        var (a, b, c) = (u.LengthSquared, u.Dot(v), v.LengthSquared);
        var diagonal = damping * (a + c);
        a += diagonal;
        c += diagonal;
        var determinant = a * c - b * b;
        if (!(determinant > 0))
            return false;
        var (g0, g1) = (u.Dot(offset) / scale, v.Dot(offset) / scale);
        step = new((c * g0 - b * g1) / determinant, (a * g1 - b * g0) / determinant);
        return double.IsFinite(step.X) && double.IsFinite(step.Y);
    }

    private bool TryEvaluate(Point3d? target, Point2d uv, out SurfaceProjection projection, out Vector3d su, out Vector3d sv)
    {
        projection = new(default, default, double.PositiveInfinity);
        su = sv = default;
        if (!IsFinite(uv))
            return false;
        uv = _domain.Wrap(uv);
        try
        {
            var sample = _evaluationDomain?.Wrap(uv) ?? uv;
            var (point, du, dv) = _surface.EvaluateWithDerivatives(sample.X, sample.Y);
            var distance = target is Point3d spatial ? point.OffsetFrom(spatial).Length : 0;
            if (!point.IsFinite || !double.IsFinite(distance) || !du.IsFinite || !dv.IsFinite)
                return false;
            projection = new(uv, point, distance);
            (su, sv) = (du, dv);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private Seed[] CreateGrid()
    {
        var us = ReadStarts(_domain.U, ReadKnots(useU: true));
        var vs = ReadStarts(_domain.V, ReadKnots(useU: false));
        while ((long)us.Length * vs.Length > MaxGridSize)
        {
            if (us.Length >= vs.Length)
                us = Thin(us);
            else
                vs = Thin(vs);
        }
        var result = new List<Seed>(us.Length * vs.Length);
        foreach (var u in us)
            foreach (var v in vs)
                if (TryEvaluate(null, new(u, v), out var sample, out _, out _))
                    result.Add(new(sample.Point, sample.Parameters));
        return [.. result];
    }

    private ReadOnlySpan<double> ReadKnots(bool useU) => _surface switch
    {
        BSplineSurface spline => useU ? spline.KnotsU : spline.KnotsV,
        HomogeneousBSplineSurface spline => useU ? spline.KnotsU : spline.KnotsV,
        PlacedRevolutionSurface3d revolution when useU == revolution.ProfileParameterFirst => revolution.Profile switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve spline => spline.Knots,
            _ => LineKnots,
        },
        _ => [],
    };

    private static double[] ReadStarts(ParameterInterval domain, ReadOnlySpan<double> knots)
    {
        var points = new SortedSet<double>();
        for (var i = 0; i <= 16; i++)
            points.Add(domain.Evaluate(i / 16d));
        if (!knots.IsEmpty)
        {
            var last = domain.Min;
            var spans = 0;
            foreach (var knot in knots)
            {
                if (knot <= last || knot >= domain.Max)
                    continue;
                AddSpan(last, knot);
                last = knot;
                if (++spans == MaxGridSize)
                    return [.. points];
            }
            AddSpan(last, domain.Max);
        }
        return [.. points];

        void AddSpan(double start, double end)
        {
            points.Add(start);
            points.Add(start + (end - start) * .25);
            points.Add(start + (end - start) * .75);
        }
    }

    private static double[] Thin(double[] axis)
    {
        var result = new double[axis.Length / 2 + 1];
        for (var i = 0; i < result.Length - 1; i++)
            result[i] = axis[2 * i];
        result[^1] = axis[^1];
        return result;
    }

    private static bool IsFinite(Point2d p) => double.IsFinite(p.X) && double.IsFinite(p.Y);

    internal Point2d NormalizeStationParameters(Point2d parameters) =>
        _grid is null ? parameters : (_evaluationDomain ?? _domain).Wrap(_domain.Clamp(parameters));

    private readonly record struct Seed(Point3d Point, Point2d Parameters);

    private readonly record struct Domain(ParameterInterval U, ParameterInterval V, bool PeriodicU, bool PeriodicV)
    {
        internal Domain((double Start, double End) u, (double Start, double End) v, (bool U, bool V) periodic)
            : this(new(u.Start, u.End), new(v.Start, v.End), periodic.U, periodic.V) { }

        internal Point2d Clamp(Point2d parameters) =>
            new(PeriodicU ? parameters.X : U.Clamp(parameters.X), PeriodicV ? parameters.Y : V.Clamp(parameters.Y));

        internal Point2d Wrap(Point2d parameters) =>
            new(PeriodicU ? PeriodicParameterMath.WrapInto(parameters.X, U) : parameters.X,
                PeriodicV ? PeriodicParameterMath.WrapInto(parameters.Y, V) : parameters.Y);
    }
}
