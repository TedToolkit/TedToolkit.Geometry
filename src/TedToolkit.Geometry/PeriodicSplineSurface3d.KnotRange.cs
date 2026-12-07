// Adapts partial_bound and pcurve_onto_knots in SolidCore's eval/collapse.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using static TedToolkit.Geometry.CertifiedSplinePartials;

namespace TedToolkit.Geometry;

public sealed partial class PeriodicSplineSurface3d
{
    /// <summary>Bounds the length of a polynomial surface partial over a parameter strip.</summary>
    /// <param name="axis">The differentiated axis, which varies over its active interval.</param>
    /// <param name="across">The interval on the other axis. A point interval selects one isocurve.</param>
    /// <param name="maximum">A finite upper bound in model length per unit of the differentiated parameter.</param>
    /// <param name="beyond">The maximum continuation past either end of the differentiated axis.</param>
    /// <param name="beyondAcross">The maximum continuation past an endpoint included in the across interval.</param>
    /// <returns>True when the strip and partial admit a finite bound on a net with common positive weights.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis, interval, or continuation distance is invalid.</exception>
    public bool TryGetPolynomialPartialBound(SurfaceParameterAxis axis, ParameterInterval across, out double maximum,
        double beyond = 0, double beyondAcross = 0)
    {
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        if (!double.IsFinite(across.Min) || !double.IsFinite(across.Max) || across.HasNegativeLength)
            throw new ArgumentOutOfRangeException(nameof(across));
        if (!(beyond >= 0 && double.IsFinite(beyond)))
            throw new ArgumentOutOfRangeException(nameof(beyond));
        if (!(beyondAcross >= 0 && double.IsFinite(beyondAcross)))
            throw new ArgumentOutOfRangeException(nameof(beyondAcross));
        maximum = 0;
        if (!TryBoundPolynomialPartial(ControlNet, axis == SurfaceParameterAxis.U, across,
                ScaledNumber.From(beyond), ScaledNumber.From(beyondAcross), out var bound))
            return false;
        var value = ToUpperDouble(bound);
        if (!double.IsFinite(value))
            return false;
        maximum = value;
        return true;
    }

    /// <summary>Clamps a parameter spline's controls to the active knot rectangle when its model-space movement fits the tolerance.</summary>
    /// <param name="curve">A polynomial or positive-weight rational parameter spline.</param>
    /// <param name="tolerance">A finite nonnegative bound on the permitted model-space displacement.</param>
    /// <param name="constrained">The repaired curve, or the original curve if all its controls are already in range.</param>
    /// <param name="maximumDisplacement">A finite upper bound on the displacement over the active domain of the curve.</param>
    /// <returns>True when the curve is already in range or a repair on open axes can be bounded.</returns>
    /// <remarks>The repair keeps the curve's degree, knots, and weights. On a variable-weight support it can move only one axis, along a strip whose continued weights can be certified positive.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public bool TryConstrainParameterCurve(ICurve2d curve, double tolerance,
        [NotNullWhen(true)] out ICurve2d? constrained, out double maximumDisplacement)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        constrained = null;
        maximumDisplacement = 0;
        if (IsPeriodicU || IsPeriodicV)
            return false;

        var hull = Bounds2d.Empty;
        var shiftedU = default(ScaledNumber);
        var shiftedV = default(ScaledNumber);
        var net = ControlNet;
        var polynomialSupport = net.HasCommonPositiveWeight();
        TrimControl[] affected;
        int degree;
        ICurve2d replacement;
        if (curve is BSplineCurve2d polynomial)
        {
            var points = polynomial.ControlPoints.ToArray();
            affected = polynomialSupport ? [] : new TrimControl[points.Length];
            degree = polynomial.Degree;
            for (var i = 0; i < points.Length; i++)
            {
                var p = points[i];
                var q = new Point2d(DomainU.Clamp(p.X), DomainV.Clamp(p.Y));
                hull = i == 0 ? new(q) : hull.Include(q);
                shiftedU = MaxDisplacement(shiftedU, p.X, q.X, 1);
                shiftedV = MaxDisplacement(shiftedV, p.Y, q.Y, 1);
                if (!polynomialSupport)
                    affected[i] = new(new(p, q), p.X != q.X, p.Y != q.Y);
                points[i] = q;
            }
            replacement = shiftedU.IsZero && shiftedV.IsZero ? curve : new BSplineCurve2d(polynomial.Degree, points, polynomial.Knots);
        }
        else if (curve is HomogeneousBSplineCurve2d rational)
        {
            var points = rational.ControlPoints.ToArray();
            affected = polynomialSupport ? [] : new TrimControl[points.Length];
            degree = rational.Degree;
            for (var i = 0; i < points.Length; i++)
            {
                var (numerator, weight) = points[i];
                if (!(weight > 0) || !TryClampNumerator(numerator.X, weight, DomainU, out var x, out var u) ||
                    !TryClampNumerator(numerator.Y, weight, DomainV, out var y, out var v))
                    return false;
                var uBounds = ProjectedControlHull(x, weight, u, DomainU);
                var vBounds = ProjectedControlHull(y, weight, v, DomainV);
                var lower = new Point2d(uBounds.Min, vBounds.Min);
                var upper = new Point2d(uBounds.Max, vBounds.Max);
                hull = i == 0 ? new(lower, upper) : hull.Include(lower).Include(upper);
                shiftedU = MaxDisplacement(shiftedU, numerator.X, x, weight);
                shiftedV = MaxDisplacement(shiftedV, numerator.Y, y, weight);
                if (!polynomialSupport)
                {
                    var originalU = ProjectedControlHull(numerator.X, weight, numerator.X / weight);
                    var originalV = ProjectedControlHull(numerator.Y, weight, numerator.Y / weight);
                    var strip = new Bounds2d(originalU.Union(uBounds), originalV.Union(vBounds));
                    affected[i] = new(strip, numerator.X != x, numerator.Y != y);
                }
                points[i] = new(new(x, y), weight);
            }
            replacement = shiftedU.IsZero && shiftedV.IsZero ? curve : new HomogeneousBSplineCurve2d(rational.Degree, points, rational.Knots);
        }
        else
        {
            return false;
        }

        var bounded = polynomialSupport
            ? TryBoundPolynomialRepair(net, hull, shiftedU, shiftedV, out var shift)
            : TryBoundRationalRepair(net, affected, degree, shiftedU, shiftedV, tolerance, out shift);
        if (!bounded)
            return false;
        var movement = ToUpperDouble(Grow(shift, 8));
        if (movement > tolerance)
            return false;
        constrained = replacement;
        maximumDisplacement = movement;
        return true;
    }

    private static bool TryBoundPolynomialRepair(Net net, Bounds2d hull, ScaledNumber shiftedU, ScaledNumber shiftedV,
        out ScaledNumber shift)
    {
        shift = default;
        var boundU = default(ScaledNumber);
        var boundV = default(ScaledNumber);
        // Move U at the original V first, then V at the clamped U.
        if ((!shiftedU.IsZero && !TryBoundPolynomialPartial(net, true, hull.V, shiftedU, shiftedV, out boundU)) ||
            (!shiftedV.IsZero && !TryBoundPolynomialPartial(net, false, hull.U, shiftedV, default, out boundV)))
            return false;
        shift = shiftedU.Multiply(boundU).Add(shiftedV.Multiply(boundV));
        return true;
    }

    private static bool TryBoundRationalRepair(Net net, ReadOnlySpan<TrimControl> controls, int degree,
        ScaledNumber shiftedU, ScaledNumber shiftedV, double tolerance, out ScaledNumber shift)
    {
        shift = default;
        if (shiftedU.IsZero && shiftedV.IsZero)
            return true;
        if (!shiftedU.IsZero && !shiftedV.IsZero)
            return false;
        var alongU = !shiftedU.IsZero;
        var distance = alongU ? shiftedU : shiftedV;
        var strip = Bounds2d.Empty;
        var last = -1;
        // Include exactly the neighbors that can share a nonzero basis with a moved control.
        for (var i = 0; i < controls.Length; i++)
        {
            if (!(alongU ? controls[i].MovedU : controls[i].MovedV))
                continue;
            var first = Math.Max(last + 1, i - degree);
            var end = i + Math.Min(degree, controls.Length - 1 - i);
            if (last < 0)
                strip = controls[first++].Bounds;
            for (var j = first; j <= end; j++)
                strip = strip.Include(controls[j].Bounds.Min).Include(controls[j].Bounds.Max);
            last = end;
        }
        var along = alongU ? strip.U : strip.V;
        var across = alongU ? strip.V : strip.U;
        if (last < 0 || !double.IsFinite(along.Min) || !double.IsFinite(along.Max) ||
            !double.IsFinite(across.Min) || !double.IsFinite(across.Max) ||
            !TryBoundRationalPartial(net, alongU, along, across, ScaledNumber.From(tolerance).Divide(distance),
                out var bound, out var translationError))
            return false;
        shift = distance.Multiply(bound).Add(translationError.Multiply(ScaledNumber.From(2)));
        return true;
    }

    private static ScaledNumber MaxDisplacement(ScaledNumber bound, double a, double b, double weight)
    {
        var change = Grow(Absolute(ScaledNumber.From(a).Subtract(ScaledNumber.From(b)))
            .Divide(ScaledNumber.From(weight)), 4);
        return bound.MagnitudeWithin(change) ? change : bound;
    }

    private static bool TryClampNumerator(double value, double weight, ParameterInterval domain, out double numerator, out double point)
    {
        numerator = value;
        point = value / weight;
        if (!double.IsFinite(point))
            return false;
        var lower = CompareToWeightedEndpoint(value, weight, domain.Min).Significand < 0;
        var upper = CompareToWeightedEndpoint(value, weight, domain.Max).Significand > 0;
        if (!lower && !upper)
            return true;
        var endpoint = lower ? domain.Min : domain.Max;
        numerator = endpoint * weight;
        if (!double.IsFinite(numerator))
            return false;
        // A rounded weighted endpoint can land just outside the domain; round it inward.
        var residual = CompareToWeightedEndpoint(numerator, weight, endpoint).Significand;
        if (lower && residual < 0)
            numerator = double.BitIncrement(numerator);
        else if (upper && residual > 0)
            numerator = double.BitDecrement(numerator);
        point = numerator / weight;
        return double.IsFinite(numerator) && domain.Contains(point) &&
            CompareToWeightedEndpoint(numerator, weight, domain.Min).Significand >= 0 &&
            CompareToWeightedEndpoint(numerator, weight, domain.Max).Significand <= 0;
    }

    private static ScaledNumber CompareToWeightedEndpoint(double numerator, double weight, double boundary) =>
        ScaledNumber.DifferenceOfProducts(ScaledNumber.From(numerator), ScaledNumber.From(1),
            ScaledNumber.From(boundary), ScaledNumber.From(weight));

    private static ParameterInterval ProjectedControlHull(double numerator, double weight, double point, ParameterInterval? domain = null)
    {
        var residual = CompareToWeightedEndpoint(numerator, weight, point).Significand;
        var lower = residual < 0 ? double.BitDecrement(point) : point;
        var upper = residual > 0 ? double.BitIncrement(point) : point;
        if (domain is { } bounds)
            return new(bounds.Clamp(lower), bounds.Clamp(upper));
        return new(lower, upper);
    }

    private readonly record struct TrimControl(Bounds2d Bounds, bool MovedU, bool MovedV);
}
