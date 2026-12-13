// Adapts EvaluateDefinition in SolidCore's blend/fillet_section/definition.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A G² through G⁴ blend evaluated from two constant support offsets and their contacts.</summary>
/// <remarks>U follows the leader's original parameter, and V crosses the section from the first support to the second.
/// Each evaluation starts from the supplied UV curves. The support surfaces and curves must remain stable while retained.</remarks>
public sealed class HighOrderRoundSurface3d : ProceduralBlendDefinition3d
{
    internal HighOrderRoundSurface3d(RollingBallSupport first, RollingBallSupport second, ICurve3d leader,
        ICurve2d firstSeed, ICurve2d secondSeed, ParameterInterval domain, int order, double? thumbweight, double tolerance)
        : base(first, second, leader, firstSeed, secondSeed, domain, tolerance)
    {
        Order = order;
        Thumbweight = thumbweight;
        PlanarRound = PlanarRoundChart.CreateHighOrder(first, second, leader, order, thumbweight) ??
            CylindricalRoundSpine.Create(first, second, leader, firstSeed, secondSeed, order, thumbweight);
        if (PlanarRound is null)
            CoaxialRound = CoaxialHighOrderRoundChart.Create(this);
    }

    internal override PlanarRoundChart? PlanarRound { get; }
    internal CoaxialHighOrderRoundChart? CoaxialRound { get; }

    /// <summary>Gets the section contact order.</summary>
    public int Order { get; }

    /// <summary>Gets the fixed shape weight, or null when the weight follows the station's wedge.</summary>
    public double? Thumbweight { get; }

    /// <summary>Builds and certifies the high-order rational spline form with a straight leader.</summary>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The certified spline and definition in the authored parameters on success.</param>
    /// <returns>True when the form is representable and the deviation is proved.</returns>
    /// <remarks>The supports can be two planes, or a cylinder paired with a parallel plane or cylinder.
    /// Each cylindrical support requires a constant angular seed to select the intersection branch.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The requested deviation is nonpositive or nonfinite.</exception>
    public bool TryCreatePlanarSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryCreateStraightSplineForm(maximumDeviation, out surface);

    /// <inheritdoc cref="TryCreatePlanarSplineForm"/>
    public bool TryCreateStraightSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryBuildSplineForm(Domain.U, maximumDeviation, requireStraightLeader: true, out surface);

    /// <summary>Builds and certifies a high-order rational spline form in the authored chart.</summary>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The certified spline and its definition on success.</param>
    /// <returns>True when the form is representable and the deviation is proved.</returns>
    /// <remarks>Certification on general spline support cells requires regular contacts and a straight or smooth
    /// spline leader. Both a fixed thumbweight and the station-dependent equal-area weight are supported.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The requested deviation is nonpositive or nonfinite.</exception>
    public bool TryCreateSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryCreateSplineForm(Domain.U, maximumDeviation, out surface);

    /// <summary>Builds and certifies a high-order rational spline form over a clipped leader interval.</summary>
    /// <param name="leaderInterval">The positive-width interval within the definition's leader domain.</param>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The clipped form and its definition on success.</param>
    /// <returns>True when the form is representable and the deviation is proved.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval or deviation is outside its valid range.</exception>
    public bool TryCreateSplineForm(ParameterInterval leaderInterval, double maximumDeviation,
        [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryBuildSplineForm(leaderInterval, maximumDeviation, requireStraightLeader: false, out surface);

    private bool TryBuildSplineForm(ParameterInterval leaderInterval, double maximumDeviation, bool requireStraightLeader,
        [NotNullWhen(true)] out ProceduralBlendSurface3d? surface)
    {
        if (!Domain.U.Contains(leaderInterval.Min) || !Domain.U.Contains(leaderInterval.Max) || !(leaderInterval.Length > 0))
            throw new ArgumentOutOfRangeException(nameof(leaderInterval));
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        if (requireStraightLeader && !PlanarBlendSpine.TryReadLeader(Leader, out _, out _))
        {
            surface = null;
            return false;
        }
        return PlanarRound is { } chart
            ? PlanarRoundChart.TryCreateForm(this, new(leaderInterval, Domain.V), chart, maximumDeviation, out surface)
            : RoundSpanChart.TryBuildForm(this, leaderInterval, maximumDeviation, out surface);
    }

    /// <inheritdoc/>
    public override Point3d Evaluate(double u, double v, SplineKnotSide side) =>
        ExactRoundBuilder.EvaluateHighOrderDefinition(this, u, v, side, includeAlong: false).Point;

    /// <inheritdoc/>
    public override (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v,
        SplineKnotSide side) => ExactRoundBuilder.EvaluateHighOrderDefinition(this, u, v, side, includeAlong: true);
}

public static partial class ExactRoundBuilder
{
    /// <summary>Creates an evaluable high-order blend definition with constant signed offsets.</summary>
    /// <param name="first">The first plane, spline or certified ball patch and its signed offset.</param>
    /// <param name="second">The other support and its finite nonzero signed offset.</param>
    /// <param name="leader">The spatial curve defining the section planes.</param>
    /// <param name="firstSeed">Approximate first-support UV contacts in the leader's parameter units.</param>
    /// <param name="secondSeed">Approximate second-support UV contacts in the leader's parameter units.</param>
    /// <param name="order">The contact order, from two through four.</param>
    /// <param name="thumbweight">A finite shape weight below one, or null for equal area at each station.</param>
    /// <param name="tolerance">The finite positive residual tolerance in model units.</param>
    /// <returns>The definition over the common active interval of the leader and both seeds.</returns>
    /// <exception cref="ArgumentNullException">A surface or curve is null.</exception>
    /// <exception cref="ArgumentException">The offsets are invalid, or the curves have no finite common interval of positive width.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The order, thumbweight or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A support cannot supply the required derivatives.</exception>
    public static HighOrderRoundSurface3d CreateHighOrderRoundSurface(RollingBallSupport first, RollingBallSupport second,
        ICurve3d leader, ICurve2d firstSeed, ICurve2d secondSeed, int order, double? thumbweight = null, double tolerance = 1e-9)
    {
        ValidateSectionOrder(order);
        if (thumbweight is { } weight)
            ValidateThumbweight(weight);
        ValidatePositiveRoundOffsets(first, second, tolerance);
        var domain = ReadRoundDefinitionDomain(first, second, leader, firstSeed, secondSeed);
        return new(first, second, leader, firstSeed, secondSeed, domain, order, thumbweight, tolerance);
    }

    internal static ParameterInterval ReadRoundDefinitionDomain(RollingBallSupport first, RollingBallSupport second,
        ICurve3d leader, ICurve2d firstSeed, ICurve2d secondSeed, BSplineCurve? radiusLaw = null)
    {
        ArgumentNullException.ThrowIfNull(leader);
        ArgumentNullException.ThrowIfNull(firstSeed);
        ArgumentNullException.ThrowIfNull(secondSeed);
        if (!SupportsRoundDefinition(first.Surface) || !SupportsRoundDefinition(second.Surface))
            throw new NotSupportedException("The blend definition requires a plane, cylinder, or supported spline surface.");
        var lower = Math.Max(leader.DomainStart, Math.Max(firstSeed.DomainStart, secondSeed.DomainStart));
        var upper = Math.Min(leader.DomainEnd, Math.Min(firstSeed.DomainEnd, secondSeed.DomainEnd));
        if (radiusLaw is not null)
        {
            lower = Math.Max(lower, radiusLaw.DomainStart);
            upper = Math.Min(upper, radiusLaw.DomainEnd);
        }
        if (!(upper > lower && double.IsFinite(upper - lower)))
            throw new ArgumentException("The definition curves require a finite common interval of positive width.");
        return new(lower, upper);

        static bool SupportsRoundDefinition(ISurface3d surface) =>
            surface is PlanarSurface3d or CylinderSurface3d or BSplineSurface or HomogeneousBSplineSurface or BallPatchSurface3d;
    }

    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateHighOrderDefinition(
        HighOrderRoundSurface3d definition, double u, double v, SplineKnotSide side, bool includeAlong, bool continueSection = false)
    {
        var outside = continueSection && double.IsFinite(v) && (v < 0 || v > 1);
        side = ReadRoundDefinitionSide(definition.Domain, u, outside ? Math.Clamp(v, 0, 1) : v, side);
        if (definition.PlanarRound is { } planar)
        {
            if (outside && !BlendSectionContinuation.HasPositiveWeights(v, planar.Thumbweight!.Value))
                throw new ArithmeticException("The continued section has a vanishing weight.");
            return planar.Evaluate(u, v, includeAlong);
        }
        if (definition.CoaxialRound is { } coaxial)
        {
            if (!coaxial.TryEvaluate(u, v, side, includeAlong ? 1 : 0, out var jet))
                throw new ArithmeticException("The coaxial high-order section exceeds its finite or positive-weight range.");
            return (jet.Position, jet.DerivativeU, jet.DerivativeV);
        }
        var leader = definition.Leader.EvaluateJet(u, side);
        if (!leader.Position.IsFinite || !leader.FirstDerivative.TryNormalizeDirection(out var tangent))
            throw new ArithmeticException("The leader has no regular tangent at this station.");
        StationMotion? motion = null;
        if (includeAlong)
        {
            var scale = leader.FirstDerivative.MaximumMagnitude;
            var acceleration = leader.SecondDerivative.Divide(scale);
            var tangentRate = acceleration.Subtract(tangent.Scale(acceleration.Dot(tangent)))
                .Divide(leader.FirstDerivative.Divide(scale).Length);
            if (!tangentRate.IsFinite)
                throw new ArithmeticException("The leader's tangent rate is not finite.");
            motion = new(leader.FirstDerivative, tangentRate);
        }
        var first = ReadDefinitionSeed(definition.First, definition.FirstSeed, u, side, definition.Order, out var firstDirection);
        var second = ReadDefinitionSeed(definition.Second, definition.SecondSeed, u, side, definition.Order, out var secondDirection);
        if (!Solve(first, second, out var station, out var rates))
            throw new ArithmeticException("The high-order round contacts could not be solved at this station.");
        // Seeds can be approximate. Select the sided contact again at the
        // solved feet, as SolidCore does for a definition's knot station.
        var atFirst = ReadDefinitionContact(first.Support, station.First.Parameters, firstDirection, definition.Order);
        var atSecond = ReadDefinitionContact(second.Support, station.Second.Parameters, secondDirection, definition.Order);
        if (HasSide(first) || HasSide(second) || HasSide(atFirst) || HasSide(atSecond))
        {
            if (!Solve(atFirst, atSecond, out station, out rates))
                throw new ArithmeticException("The high-order round's sided contacts could not be solved at this station.");
        }
        if (!includeAlong && !outside)
            return (station.Section.Evaluate(v), default, default);

        var (point, across) = outside ? EvaluateContinuedSection(station, definition.Order, v, includeAlong)
            : station.Section.EvaluateWithDerivative(v);
        if (!includeAlong)
            return (point, default, default);
        // The leader derivative uses one more support derivative than the
        // section itself. At a C^n support join, retain the section from the
        // actual contact and use the requested side for its leader rate.
        var rateFirst = ReadDefinitionContact(first.Support, station.First.Parameters, firstDirection, definition.Order + 1);
        var rateSecond = ReadDefinitionContact(second.Support, station.Second.Parameters, secondDirection, definition.Order + 1);
        var rateStation = station;
        if (DifferentSides(rateFirst, atFirst) || DifferentSides(rateSecond, atSecond))
        {
            if (!Solve(rateFirst, rateSecond, out rateStation, out rates))
                throw new ArithmeticException("The high-order round's sided contact rates could not be solved at this station.");
        }
        var along = ReadDefinitionSectionRate(rateStation, rates, definition.Order, v);
        if (!along.IsFinite)
            throw new ArithmeticException("The high-order round's leader derivative exceeds the finite range.");
        return (point, along, across);

        bool Solve(RoundStationSupport a, RoundStationSupport b,
            [NotNullWhen(true)] out HighOrderRoundStation? section, out RoundSectionRates sectionRates) =>
            SolveRoundStation(a, b, leader.Position, tangent, definition.Order, definition.Thumbweight, definition.Tolerance,
                out section, out sectionRates, motion);

        static bool HasSide(RoundStationSupport support) => support.SideU.HasValue || support.SideV.HasValue;
        static bool DifferentSides(RoundStationSupport a, RoundStationSupport b) => a.SideU != b.SideU || a.SideV != b.SideV;
    }

    private static (Point3d Point, Vector3d Across) EvaluateContinuedSection(HighOrderRoundStation station,
        int order, double v, bool includeDerivative)
    {
        if (!BlendSectionContinuation.HasPositiveWeights(v, station.Thumbweight))
            throw new ArithmeticException("The continued section has a vanishing weight.");
        var t = new StationScalar(v, includeDerivative ? 1 : 0);
        var complement = 1 - t;
        var w = station.Thumbweight;
        var first = Power(complement, order + 1);
        var second = Power(t, order + 1);
        var origin = station.First.Point;
        var a = Rail(station.First.RadiusDerivatives, (0 - t) / (1 - complement * w));
        var b = Rail(station.Second.RadiusDerivatives, (0 - complement) / (1 - t * w));
        b += new StationVector(station.Second.Point.OffsetFrom(origin), default);
        var value = (a * first + b * second) / (first + second);
        var point = origin.Along(value.Value, 1);
        if (!point.IsFinite || !value.Rate.IsFinite)
            throw new ArithmeticException("The continued high-order section exceeds the finite range.");
        return (point, value.Rate);

        static StationScalar Power(StationScalar t, int exponent)
        {
            StationScalar result = 1;
            for (var i = 0; i < exponent; i++)
                result *= t;
            return result;
        }

        static StationVector Rail(ReadOnlySpan<Vector3d> derivatives, StationScalar delta)
        {
            ReadOnlySpan<double> factorial = [1, 1, 2, 6, 24];
            var result = default(StationVector);
            for (var i = derivatives.Length; i > 0; i--)
                result = result * delta + new StationVector(derivatives[i - 1].Divide(factorial[i]), default);
            return result * delta;
        }
    }

    internal static SplineKnotSide ReadRoundDefinitionSide(Bounds2d domain, double u, double v, SplineKnotSide side,
        bool alongV = false)
    {
        if (!domain.U.Contains(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!domain.V.Contains(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        var parameter = alongV ? v : u;
        var interval = alongV ? domain.V : domain.U;
        return parameter == interval.Min ? SplineKnotSide.Right : parameter == interval.Max ? SplineKnotSide.Left : side;
    }

    private static RoundStationSupport ReadDefinitionSeed(RollingBallSupport support, ICurve2d curve,
        double parameter, SplineKnotSide side, int derivativeOrder) =>
        ReadDefinitionSeed(support, curve, parameter, side, derivativeOrder, out _);

    private static RoundStationSupport ReadDefinitionSeed(RollingBallSupport support, ICurve2d curve,
        double parameter, SplineKnotSide side, int derivativeOrder, out Vector2d traversal)
    {
        var (seed, direction) = curve.EvaluateWithDerivative(parameter, side);
        if (!double.IsFinite(direction.X) || !double.IsFinite(direction.Y))
            throw new ArithmeticException("The contact seed has a nonfinite tangent.");
        traversal = side == SplineKnotSide.Right ? direction : new(-direction.X, -direction.Y);
        return ReadDefinitionContact(support, seed, traversal, derivativeOrder);
    }

    private static RoundStationSupport ReadDefinitionContact(RollingBallSupport support, Point2d seed,
        Vector2d traversal, int derivativeOrder)
    {
        return support.Surface switch
        {
            BSplineSurface spline => ReadSplineSeed(spline.KnotsU, spline.DegreeU, spline.KnotsV, spline.DegreeV),
            HomogeneousBSplineSurface spline => ReadSplineSeed(spline.KnotsU, spline.DegreeU, spline.KnotsV, spline.DegreeV),
            BallPatchSurface3d ball => ReadSplineSeed(ball.Spline.KnotsU, ball.Spline.DegreeU, ball.Spline.KnotsV, ball.Spline.DegreeV),
            _ => new(support, seed),
        };

        RoundStationSupport ReadSplineSeed(ReadOnlySpan<double> knotsU, int degreeU, ReadOnlySpan<double> knotsV, int degreeV) =>
            new(support, seed, ReadDefinitionKnotSide(knotsU, degreeU, seed.X, traversal.X, derivativeOrder),
                ReadDefinitionKnotSide(knotsV, degreeV, seed.Y, traversal.Y, derivativeOrder));
    }

    private static SplineKnotSide? ReadDefinitionKnotSide(ReadOnlySpan<double> knots, int degree,
        double parameter, double rate, int order)
    {
        var end = knots.Length - degree - 1;
        if (rate == 0 || !double.IsFinite(parameter) || parameter <= knots[degree] || parameter >= knots[end])
            return null;
        var span = SplineBasis.FindSpan(knots, degree, parameter);
        var knot = parameter - knots[span] <= knots[span + 1] - parameter ? knots[span] : knots[span + 1];
        if (knot <= knots[degree] || knot >= knots[end] || Math.Abs(parameter - knot) > 1e-9 * (1 + Math.Abs(parameter)))
            return null;
        var multiplicity = SplineBasis.FindSpan(knots, degree, knot) - SplineBasis.FindSpan(knots, degree, knot, SplineKnotSide.Left);
        return degree - multiplicity < order ? (rate > 0 ? SplineKnotSide.Right : SplineKnotSide.Left) : null;
    }

    private static Vector3d ReadDefinitionSectionRate(HighOrderRoundStation station, RoundSectionRates rates, int order, double t)
    {
        var complement = 1 - t;
        var w = new StationScalar(station.Thumbweight, rates.Thumbweight);
        var a = -t / (1 - w * complement);
        var b = -complement / (1 - w * t);
        var aBlend = Math.Pow(complement, order + 1);
        var bBlend = Math.Pow(t, order + 1);
        return ReadRailRate(station.First.RadiusDerivatives, rates.First!, a).Scale(aBlend / (aBlend + bBlend))
            .Add(ReadRailRate(station.Second.RadiusDerivatives, rates.Second!, b).Scale(bBlend / (aBlend + bBlend)));

        static Vector3d ReadRailRate(ReadOnlySpan<Vector3d> values, ReadOnlySpan<Vector3d> rates, StationScalar step)
        {
            var sum = default(StationVector);
            ReadOnlySpan<double> factorial = [1, 1, 2, 6, 24];
            for (var i = values.Length; i >= 1; i--)
                sum = sum * step + new StationVector(values[i - 1].Divide(factorial[i]), rates[i].Divide(factorial[i]));
            return (sum * step).Rate.Add(rates[0]);
        }
    }
}
