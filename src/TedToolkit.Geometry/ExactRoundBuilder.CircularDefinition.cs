// Adapts the circular branch of SolidCore's blend/fillet_section/definition.rs. See NOTICE.

using static TedToolkit.Geometry.CertifiedSplinePartials;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Creates an exact circular rolling-ball definition with a constant or spline radius.</summary>
    /// <param name="first">The first support and signed offset.</param>
    /// <param name="second">The second support and signed offset.</param>
    /// <param name="leader">The regular guide defining each station plane. A variable-radius first partial requires its third derivative.</param>
    /// <param name="firstSeed">The initial contact UV curve on the first support, in the leader's parameter.</param>
    /// <param name="secondSeed">The initial contact UV curve on the second support, in the leader's parameter.</param>
    /// <param name="radiusLaw">A spline with positive X coordinate at each evaluated station, or null to use the offsets'
    /// shared magnitude. With a law, the offsets supply only the signs.</param>
    /// <param name="tolerance">The finite positive contact tolerance in model units.</param>
    /// <returns>The surface over the common interval of the curves.</returns>
    /// <remarks>On parallel analytic supports with a straight leader, a constant angular seed on each cylinder
    /// selects the intersection branch. Other cylinders use the local seeded contact solve.</remarks>
    /// <exception cref="ArgumentNullException">A support, leader, or seed is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The offsets are invalid or the curves have no common interval of positive width.</exception>
    /// <exception cref="NotSupportedException">A support cannot supply the required derivatives.</exception>
    public static CircularRoundSurface3d CreateCircularRoundSurface(RollingBallSupport first, RollingBallSupport second,
        ICurve3d leader, ICurve2d firstSeed, ICurve2d secondSeed, BSplineCurve? radiusLaw = null, double tolerance = 1e-9)
    {
        if (radiusLaw is null)
            _ = ValidateRoundOffsets(first, second, tolerance);
        else
        {
            ArgumentNullException.ThrowIfNull(first.Surface);
            ArgumentNullException.ThrowIfNull(second.Surface);
            if (!(tolerance > 0 && double.IsFinite(tolerance)))
                throw new ArgumentOutOfRangeException(nameof(tolerance));
            if (first.SignedOffset == 0 || !double.IsFinite(first.SignedOffset) ||
                second.SignedOffset == 0 || !double.IsFinite(second.SignedOffset))
                throw new ArgumentException("A signed support offset must be finite and nonzero.");
        }

        var domain = ReadRoundDefinitionDomain(first, second, leader, firstSeed, secondSeed, radiusLaw);
        return new(first, second, leader, firstSeed, secondSeed, domain, radiusLaw, tolerance);
    }

    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateCircularDefinition(
        CircularRoundSurface3d definition, double u, double v, SplineKnotSide side, bool includePartials, bool continueSection = false)
    {
        side = ReadRoundDefinitionSide(definition.Domain, u, continueSection && double.IsFinite(v) ? Math.Clamp(v, 0, 1) : v, side);
        if (definition.PlanarRound is { } planar)
            return planar.Evaluate(u, v, includePartials);
        var leader = definition.Leader.EvaluateJet(u, side);
        if (!leader.Position.IsFinite || !leader.FirstDerivative.TryNormalizeDirection(out var tangent))
            throw new ArithmeticException("The leader has no regular tangent at this station.");

        var first = definition.First;
        var second = definition.Second;
        var varying = definition.RadiusLaw is not null;
        var radiusRate = 0d;
        var radiusAcceleration = 0d;
        if (definition.RadiusLaw is { } law)
        {
            Span<Vector3d> lawPartials = stackalloc Vector3d[includePartials ? 2 : 1];
            var radius = law.EvaluateDerivatives(u, lawPartials, side).X;
            if (!(radius > 0 && double.IsFinite(radius)))
                throw new ArithmeticException("The radius law must be positive at the evaluated station.");
            first = first with { SignedOffset = Math.CopySign(radius, first.SignedOffset) };
            second = second with { SignedOffset = Math.CopySign(radius, second.SignedOffset) };
            radiusRate = lawPartials[0].X;
            if (includePartials)
                radiusAcceleration = lawPartials[1].X;
            if (definition.CylindricalSpine is { } cylindrical &&
                CylindricalRadiusLawChart.TryEvaluate(cylindrical, Math.Sign(first.SignedOffset), Math.Sign(second.SignedOffset),
                    u, v, radius, radiusRate, radiusAcceleration, includePartials, out var analytic))
                return analytic;
        }

        var order = includePartials && varying ? 3 : 2;
        var firstSeed = ReadDefinitionSeed(first, definition.FirstSeed, u, side, order);
        var secondSeed = ReadDefinitionSeed(second, definition.SecondSeed, u, side, order);
        Span<Vector3d> a = stackalloc Vector3d[StationCount];
        Span<Vector3d> b = stackalloc Vector3d[StationCount];
        if (!TrySolveStationContacts(firstSeed, secondSeed, leader.Position, tangent, definition.Tolerance, order, a, b,
            out _, out _, out var system))
            throw new ArithmeticException("The circular round contacts could not be solved at this station.");

        var center = new StationVector(system.First.Center, default);
        var firstFoot = new StationVector(a[0].AsPoint().OffsetFrom(leader.Position), default);
        var secondFoot = new StationVector(b[0].AsPoint().OffsetFrom(leader.Position), default);
        if (varying || includePartials)
        {
            var firstRate = Math.Sign(first.SignedOffset) * radiusRate;
            var secondRate = Math.Sign(second.SignedOffset) * radiusRate;
            var fixedFirst = system.First.Normal.Scale(firstRate);
            var fixedSecond = system.Second.Normal.Scale(secondRate);
            Span<double> rates = stackalloc double[4];
            if (!TrySolveStationRates(system, leader, tangent, fixedFirst, fixedSecond, rates, out var tangentRate))
                throw new ArithmeticException("The contact rates could not be solved.");

            center = center with { Rate = fixedFirst.Add(system.First.Apply(rates[0], rates[1])) };
            firstFoot = firstFoot with { Rate = ReadFootRate(a, rates[0], rates[1]) };
            secondFoot = secondFoot with { Rate = ReadFootRate(b, rates[2], rates[3]) };
            if (varying)
            {
                var centerAcceleration = default(Vector3d);
                if (includePartials)
                {
                    if (leader.ThirdDerivative is not { IsFinite: true } jerk ||
                        !TryReadOffsetAcceleration(a, rates[0], rates[1], first.SignedOffset, firstRate,
                            Math.Sign(first.SignedOffset) * radiusAcceleration, out var firstAcceleration) ||
                        !TryReadOffsetAcceleration(b, rates[2], rates[3], second.SignedOffset, secondRate,
                            Math.Sign(second.SignedOffset) * radiusAcceleration, out var secondAcceleration))
                        throw new ArithmeticException("The circular section requires finite second contact rates and a third leader derivative.");
                    var tangentAcceleration = ScaleStationTangentDerivative(leader.FirstDerivative, jerk);
                    var planeAcceleration = firstAcceleration.Subtract(leader.SecondDerivative).Dot(tangent)
                        + 2 * center.Rate.Subtract(leader.FirstDerivative).Dot(tangentRate)
                        + center.Value.Dot(tangentAcceleration);
                    if (!system.TrySolve(firstAcceleration.Subtract(secondAcceleration), planeAcceleration, rates))
                        throw new ArithmeticException("The contact accelerations could not be solved.");
                    centerAcceleration = firstAcceleration.Add(system.First.Apply(rates[0], rates[1]));
                }
                center = ReadTouchCircleCenter(center, centerAcceleration, firstFoot, includePartials);
            }
        }
        return ReadCircularSection(leader.Position, center, firstFoot, secondFoot, v, includePartials);
    }

    private static bool TryReadOffsetAcceleration(ReadOnlySpan<Vector3d> partials, double u, double v, double offset,
        double offsetRate, double offsetAcceleration, out Vector3d acceleration)
    {
        acceleration = default;
        // Differentiate the first-order path at a moving origin. The mixed coefficient
        // gives the acceleration with UV velocity held fixed; the Jacobian supplies the rest.
        Span<StationScalar> uPath = [new(0, u), u];
        Span<StationScalar> vPath = [new(0, v), v];
        Span<StationVector> foot = stackalloc StationVector[2];
        Span<StationVector> normal = stackalloc StationVector[2];
        if (!TryComposeFootAndNormal(partials, uPath, vPath, 1, true, foot, normal))
            return false;
        acceleration = foot[1].Rate.Add(normal[1].Rate.Scale(offset))
            .Add(normal[0].Rate.Scale(2 * offsetRate)).Add(normal[0].Value.Scale(offsetAcceleration));
        return acceleration.IsFinite;
    }

    private static StationVector ReadTouchCircleCenter(StationVector ball, Vector3d acceleration,
        StationVector foot, bool includePartials)
    {
        var scale = ball.Rate.MaximumMagnitude;
        if (!(scale > 0 && double.IsFinite(scale)))
            throw new ArithmeticException("The rolling-ball center has no regular tangent.");
        var velocity = new StationVector(ball.Rate.Divide(scale), acceleration.Divide(scale));
        var shift = velocity * ((foot - ball).Dot(velocity) / velocity.Dot(velocity));
        return includePartials ? ball + shift : new(ball.Value.Add(shift.Value), default);
    }

    private static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) ReadCircularSection(Point3d origin,
        StationVector center, StationVector first, StationVector second, double v, bool includePartials)
    {
        var a = first - center;
        var b = second - center;
        // The offset from the circle center to the midpoint of the two unit radii
        // has length cos(theta/2). That weight defines the rational arc parameter.
        var half = (Normalize(a) + Normalize(b)) * 0.5;
        var cosineSquared = half.Dot(half);
        if (!(cosineSquared.Value > 0) || first.Value == second.Value)
            throw new ArithmeticException("The contact circle has a degenerate section.");
        var weight = cosineSquared.Sqrt();
        var middle = center + (a + b) / (2 * cosineSquared);

        var t = 1 - v;
        var weightedMiddle = weight * (2 * t * v);
        var denominator = t * t + weightedMiddle + v * v;
        var point = (first * (t * t) + middle * weightedMiddle + second * (v * v)) / denominator;
        var position = origin.Along(point.Value, 1);
        if (!position.IsFinite)
            throw new ArithmeticException("The contact section exceeds the finite range.");
        if (!includePartials)
            return (position, default, default);
        var across = first.Value.Subtract(point.Value).Scale(-2 * t)
            .Add(middle.Value.Subtract(point.Value).Scale(weight.Value * (2 * (t - v))))
            .Add(second.Value.Subtract(point.Value).Scale(2 * v)).Divide(denominator.Value);
        if (!point.Rate.IsFinite || !across.IsFinite)
            throw new ArithmeticException("The contact section derivatives exceed the finite range.");
        return (position, point.Rate, across);

        static StationVector Normalize(StationVector vector)
        {
            var scale = vector.Value.MaximumMagnitude;
            if (!(scale > 0 && double.IsFinite(scale)))
                throw new ArithmeticException("The contact circle has no regular radius.");
            var scaled = vector / scale;
            return scaled / scaled.Dot(scaled).Sqrt();
        }
    }
}
