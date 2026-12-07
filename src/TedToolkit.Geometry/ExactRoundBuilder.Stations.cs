// Adapts gn_solve_station_with, gn_jacobian and gn_top_jets in SolidCore's blend/fillet_section/station.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using static TedToolkit.Geometry.CertifiedSplinePartials;

namespace TedToolkit.Geometry;

/// <summary>A rolling-ball support and the branch of its chart used to locate a section.</summary>
/// <param name="Support">The surface and signed ball offset.</param>
/// <param name="Seed">The initial guess for the contact in the support's UV coordinates.</param>
/// <param name="SideU">When supplied, pins the initial U span on the specified side of a knot at the seed.</param>
/// <param name="SideV">When supplied, pins the initial V span on the specified side of a knot at the seed.</param>
public readonly record struct RoundStationSupport(RollingBallSupport Support, Point2d Seed,
    SplineKnotSide? SideU = null, SplineKnotSide? SideV = null)
{
    internal OffsetBasisExtension? AnalyticExtension { get; init; }

    /// <summary>Creates a station support that continues a revolution when the solve leaves its source chart.</summary>
    /// <param name="revolution">A cylinder, cone, sphere, torus, or revolution of a circular profile.</param>
    /// <param name="signedOffset">The ball offset in the chosen spline orientation.</param>
    /// <param name="seed">The initial contact coordinates in the revolution's rational spline chart.</param>
    /// <param name="swapParameters">Exchanges the spline axes and expects the seed in that order.</param>
    /// <returns>The support, with continuation local to each station solve.</returns>
    /// <exception cref="ArgumentNullException">The revolution is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The signed offset is nonfinite.</exception>
    /// <exception cref="NotSupportedException">The revolution has no supported analytic continuation.</exception>
    public static RoundStationSupport FromRevolution(SurfaceOfRevolution3d revolution, double signedOffset, Point2d seed,
        bool swapParameters = false)
    {
        ArgumentNullException.ThrowIfNull(revolution);
        var offset = revolution.CreateSplineOffset(signedOffset, swapParameters);
        var extension = offset.BasisExtension;
        if (extension?.Analytic is null)
            throw new NotSupportedException("The station support does not have an analytic continuation.");
        return new(new(offset.Basis, signedOffset), seed) { AnalyticExtension = extension };
    }
}

/// <summary>A contact on a rolling-ball support at a selected section.</summary>
public sealed class RoundStationContact
{
    private readonly Vector3d[] _derivatives;

    internal RoundStationContact(Point2d parameters, Point3d point, Vector3d normal, Vector3d[] derivatives)
    {
        Parameters = parameters;
        Point = point;
        Normal = normal;
        _derivatives = derivatives;
    }

    /// <summary>Gets the solved parameter pair on the support.</summary>
    public Point2d Parameters { get; }

    /// <summary>Gets the model-space foot of the ball center.</summary>
    public Point3d Point { get; }

    /// <summary>Gets the unit normal oriented by the support's chart.</summary>
    public Vector3d Normal { get; }

    /// <summary>Gets the derivatives with respect to the radius multiplier, in ascending order starting at one.</summary>
    /// <remarks>The highest derivative retains its component along the support normal.</remarks>
    public ReadOnlySpan<Vector3d> RadiusDerivatives => _derivatives;
}

/// <summary>A solved rolling-ball section with its two support contacts.</summary>
public sealed class HighOrderRoundStation
{
    internal HighOrderRoundStation(Point3d center, RoundStationContact first, RoundStationContact second,
        BSplineCurve section, double thumbweight)
    {
        Center = center;
        First = first;
        Second = second;
        Section = section;
        Thumbweight = thumbweight;
    }

    /// <summary>Gets the ball center in the plane normal to the leader tangent.</summary>
    public Point3d Center { get; }

    /// <summary>Gets the contact at the section's start.</summary>
    public RoundStationContact First { get; }

    /// <summary>Gets the contact at the section's end.</summary>
    public RoundStationContact Second { get; }

    /// <summary>Gets the positive-weight rational section on [0, 1].</summary>
    public BSplineCurve Section { get; }

    /// <summary>Gets the resolved shape weight used at this station.</summary>
    public double Thumbweight { get; }
}

public static partial class ExactRoundBuilder
{
    private const int StationIterationLimit = 50;
    private const double StationStepTolerance = 1e-12;

    internal readonly record struct SupportKnotSide(bool OnFirst, bool AlongU, double Knot, SplineKnotSide Side)
    {
        internal RoundStationSupport Pin(RoundStationSupport support) => AlongU
            ? support with { Seed = new(Knot, support.Seed.Y), SideU = Side }
            : support with { Seed = new(support.Seed.X, Knot), SideV = Side };
    }

    internal static bool TryFindCertificateContacts(ProceduralBlendDefinition3d definition, double parameter, SplineKnotSide side,
        out Point2d first, out Point2d second, SupportKnotSide? pinned = null) =>
        TryFindCertificateContacts(definition, parameter, side, out first, out second, [], pinned);

    internal static bool TryFindCertificateContacts(ProceduralBlendDefinition3d definition, double parameter, SplineKnotSide side,
        out Point2d first, out Point2d second, Span<Vector2d> rates, SupportKnotSide? pinned = null)
    {
        first = second = default;
        try
        {
            side = ReadRoundDefinitionSide(definition.Domain, parameter, 0, side);
            var leader = definition.Leader.EvaluateJet(parameter, side);
            if (!leader.FirstDerivative.TryNormalizeDirection(out var tangent))
                return false;
            var firstSupport = definition.First;
            var secondSupport = definition.Second;
            var radiusRate = 0d;
            if (definition is CircularRoundSurface3d { RadiusLaw: { } law })
            {
                var radius = rates.IsEmpty ? law.Evaluate(parameter, side).X : ReadRadiusRate(law, out radiusRate);
                if (!(radius > 0 && double.IsFinite(radius)))
                    return false;
                firstSupport = firstSupport with { SignedOffset = Math.CopySign(radius, firstSupport.SignedOffset) };
                secondSupport = secondSupport with { SignedOffset = Math.CopySign(radius, secondSupport.SignedOffset) };
            }
            var a = ReadDefinitionSeed(firstSupport, definition.FirstSeed, parameter, side, 2);
            var b = ReadDefinitionSeed(secondSupport, definition.SecondSeed, parameter, side, 2);
            if (pinned is { } knot)
            {
                if (knot.OnFirst)
                    a = knot.Pin(a);
                else
                    b = knot.Pin(b);
            }
            Span<Vector3d> valuesA = stackalloc Vector3d[StationCount];
            Span<Vector3d> valuesB = stackalloc Vector3d[StationCount];
            if (!TrySolveStationContacts(a, b, leader.Position, tangent, definition.Tolerance, 2, valuesA, valuesB,
                    out first, out second, out var system))
                return false;
            if (rates.IsEmpty)
                return true;
            Span<double> velocity = stackalloc double[4];
            var fixedFirst = system.First.Normal.Scale(Math.Sign(firstSupport.SignedOffset) * radiusRate);
            var fixedSecond = system.Second.Normal.Scale(Math.Sign(secondSupport.SignedOffset) * radiusRate);
            if (!TrySolveStationRates(system, leader, tangent, fixedFirst, fixedSecond, velocity, out _))
                return false;
            rates[0] = new(velocity[0], velocity[1]);
            rates[1] = new(velocity[2], velocity[3]);
            return true;

            double ReadRadiusRate(BSplineCurve law, out double rate)
            {
                var (point, derivative) = law.EvaluateWithDerivative(parameter, side);
                rate = derivative.X;
                return point.X;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Solves a rolling-ball contact pair and builds its high-order cross-section.</summary>
    /// <param name="first">The first support and its initial contact coordinates.</param>
    /// <param name="second">The second support and its initial contact coordinates.</param>
    /// <param name="leader">The curve defining the section plane by its point and tangent.</param>
    /// <param name="parameter">The station parameter on the leader.</param>
    /// <param name="order">The contact order, from two through four.</param>
    /// <param name="station">The solved section and contacts on success.</param>
    /// <param name="thumbweight">The finite shape weight below one, or null to use the station's equal-area weight.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the offset and section plane equations.</param>
    /// <returns>True when a regular contact pair and a finite section are found from the supplied seeds.</returns>
    /// <remarks>The supports can be affine planes, Cartesian or homogeneous B-splines, or certified ball patches.
    /// A support created from a revolution grows its analytic spline and restricts a contact to one turn.
    /// Other splines continue on the nearest endpoint span outside their active rectangle.
    /// The solve is local to the seeded contacts.</remarks>
    /// <exception cref="ArgumentException">A support offset is zero or nonfinite, or a seed or side is invalid.</exception>
    /// <exception cref="ArgumentNullException">A support surface or the leader is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The station parameter, contact order, shape weight, or tolerance is invalid.</exception>
    public static bool TryCreateHighOrderSectionAt(RoundStationSupport first, RoundStationSupport second, ICurve3d leader,
        double parameter, int order, [NotNullWhen(true)] out HighOrderRoundStation? station,
        double? thumbweight = null, double tolerance = 1e-9)
    {
        ArgumentNullException.ThrowIfNull(leader);
        ValidateSectionOrder(order);
        if (thumbweight is { } weight)
            ValidateThumbweight(weight);
        ValidatePositiveRoundOffsets(first.Support, second.Support, tolerance);
        ValidateStationSeed(first, nameof(first));
        ValidateStationSeed(second, nameof(second));
        if (!(double.IsFinite(parameter) && parameter >= leader.DomainStart && parameter <= leader.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));

        station = null;
        try
        {
            var jet = leader.EvaluateJet(parameter, SplineKnotSide.Right);
            if (!jet.Position.IsFinite || !jet.FirstDerivative.TryNormalizeDirection(out var tangent))
                return false;
            return SolveRoundStation(first, second, jet.Position, tangent, order, thumbweight, tolerance, out station, out _);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool SolveRoundStation(RoundStationSupport first, RoundStationSupport second, Point3d origin,
        Vector3d tangent, int order, double? thumbweight, double tolerance, [NotNullWhen(true)] out HighOrderRoundStation? station,
        out RoundSectionRates sectionRates, StationMotion? motion = null)
    {
        station = null;
        sectionRates = default;
        Span<Vector3d> a = stackalloc Vector3d[StationCount];
        Span<Vector3d> b = stackalloc Vector3d[StationCount];
        var partialOrder = motion.HasValue ? order + 1 : order;
        if (!TrySolveStationContacts(first, second, origin, tangent, tolerance, partialOrder, a, b,
                out var uv1, out var uv2, out var final) ||
            !TryRadiusJets(a, b, first.Support.SignedOffset, second.Support.SignedOffset, tangent, order, final, motion,
                out var firstJets, out var secondJets))
            return false;

        var firstPoint = a[0].AsPoint();
        var secondPoint = b[0].AsPoint();
        if (firstPoint == secondPoint)
            return false;
        var normalA = final.First.Normal;
        var normalB = final.Second.Normal;
        var center = origin.Along(final.First.Center, 1);
        if (!center.IsFinite)
            return false;
        var weight = new StationScalar(thumbweight.GetValueOrDefault(), 0);
        if (thumbweight is null && !TryResolveStationThumbweight(order, normalA, normalB, firstJets.NormalRate,
            secondJets.NormalRate, Math.Sign(first.Support.SignedOffset) * Math.Sign(second.Support.SignedOffset), motion.HasValue,
            out weight))
            return false;
        var section = CreateHighOrderSection(firstPoint, firstJets.Derivatives, secondPoint, secondJets.Derivatives, weight.Value);
        station = new(center, new(uv1, firstPoint, normalA, firstJets.Derivatives),
            new(uv2, secondPoint, normalB, secondJets.Derivatives), section, weight.Value);
        sectionRates = new(firstJets.Rates, secondJets.Rates, weight.Rate);
        return true;
    }

    internal static bool TrySolveBlendSectionContacts(RoundStationSupport first, RoundStationSupport second, Point3d origin,
        Vector3d normal, double tolerance, out Point3d center, out (Point2d Parameters, Point3d Point) firstContact,
        out (Point2d Parameters, Point3d Point) secondContact)
    {
        center = default;
        firstContact = secondContact = default;
        Span<Vector3d> a = stackalloc Vector3d[StationCount];
        Span<Vector3d> b = stackalloc Vector3d[StationCount];
        if (!TrySolveStationContacts(first, second, origin, normal, tolerance, 2, a, b,
                out var uv1, out var uv2, out var final))
            return false;
        center = origin.Along(final.First.Center, 1);
        firstContact = (uv1, a[0].AsPoint());
        secondContact = (uv2, b[0].AsPoint());
        return center.IsFinite;
    }

    private static bool TrySolveStationContacts(RoundStationSupport first, RoundStationSupport second, Point3d origin,
        Vector3d tangent, double tolerance, int partialOrder, Span<Vector3d> a, Span<Vector3d> b,
        out Point2d uv1, out Point2d uv2, out StationSystem final)
    {
        uv1 = uv2 = default;
        final = default;
        Span<double> uv = [first.Seed.X, first.Seed.Y, second.Seed.X, second.Seed.Y];
        Span<double> step = stackalloc double[4];
        var firstContinuation = first.AnalyticExtension;
        var secondContinuation = second.AnalyticExtension;
        var converged = false;
        for (var i = 0; i < StationIterationLimit; i++)
        {
            var firstPoint = new Point2d(uv[0], uv[1]);
            var secondPoint = new Point2d(uv[2], uv[3]);
            if (!TryReadStationSupport(first, ref firstContinuation, ref firstPoint, 2, a) ||
                !TryReadStationSupport(second, ref secondContinuation, ref secondPoint, 2, b) ||
                !TryStationSystem(a, b, first.Support.SignedOffset, second.Support.SignedOffset, origin, tangent,
                    out var system) || !system.TrySolve(step))
                return false;
            (uv[0], uv[1], uv[2], uv[3]) = (firstPoint.X, firstPoint.Y, secondPoint.X, secondPoint.Y);
            var relativeStep = 0d;
            for (var j = 0; j < uv.Length; j++)
            {
                uv[j] += step[j];
                relativeStep = Math.Max(relativeStep, Math.Abs(step[j]) / (1 + Math.Abs(uv[j])));
            }
            if (relativeStep <= StationStepTolerance && system.MaximumResidual <= tolerance)
            {
                converged = true;
                break;
            }
        }
        uv1 = new(uv[0], uv[1]);
        uv2 = new(uv[2], uv[3]);
        return converged && TryReadStationSupport(first, ref firstContinuation, ref uv1, partialOrder, a) &&
            TryReadStationSupport(second, ref secondContinuation, ref uv2, partialOrder, b) &&
            TryStationSystem(a, b, first.Support.SignedOffset, second.Support.SignedOffset, origin, tangent, out final) &&
            final.MaximumResidual <= tolerance;
    }

    private static bool TryResolveStationThumbweight(int order, Vector3d first, Vector3d second,
        Vector3d firstRate, Vector3d secondRate, int sign, bool moving, out StationScalar weight)
    {
        weight = default;
        var sine = first.Cross(second).Length;
        var sweep = Math.Atan2(sine, sign * first.Dot(second));
        try
        {
            var resolved = GetEqualAreaThumbweight(order, Math.PI - sweep);
            if (!moving)
            {
                weight = resolved;
                return true;
            }
            var halfAngleRate = -sign * (firstRate.Dot(second) + first.Dot(secondRate)) / (2 * sine);
            var half = .5 * sweep;
            var areaSlope = ReadSectionAreaIntegral(order, resolved, differentiate: true);
            var targetSlope = ReadCircleAreaTarget(half, differentiate: true);
            var rate = targetSlope * halfAngleRate / areaSlope;
            weight = new(resolved, rate);
            return areaSlope < 0 && double.IsFinite(rate);
        }
        catch (ArgumentOutOfRangeException)
        {
            return false;
        }
    }

    private static int StationIndex(int u, int v) => Index(u, v, StationOrder);

    private static bool TryReadStationSupport(RoundStationSupport item, ref OffsetBasisExtension? continuation, ref Point2d uv,
        int order, Span<Vector3d> partials)
    {
        if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
            return false;
        partials.Clear();
        if (continuation is { } extension)
        {
            continuation = extension.PrepareContact(uv);
            uv = continuation.ConstrainContact(uv);
            var chart = continuation.SourceDomain.Contains(uv) ? continuation.Original : continuation.Extended ?? continuation.Original;
            return ReadStationSpline(new Net(chart), item with { Seed = continuation.ConstrainContact(item.Seed) }, uv, order, partials);
        }
        return item.Support.Surface switch
        {
            PlanarSurface3d plane => ReadStationPlane(plane, uv, partials),
            CylinderSurface3d cylinder => ReadStationCylinder(cylinder, uv, order, partials),
            BSplineSurface spline => ReadStationSpline(new Net(spline), item, uv, order, partials),
            HomogeneousBSplineSurface spline => ReadStationSpline(new Net(spline), item, uv, order, partials),
            BallPatchSurface3d ball => ReadStationSpline(new Net(ball.Spline), item, uv, order, partials),
            _ => false,
        };
    }

    private static bool ReadStationPlane(PlanarSurface3d plane, Point2d uv, Span<Vector3d> partials)
    {
        partials[0] = plane.Evaluate(uv.X, uv.Y).OffsetFrom(default);
        partials[StationIndex(1, 0)] = plane.AxisU;
        partials[StationIndex(0, 1)] = plane.AxisV;
        return true;
    }

    private static bool ReadStationCylinder(CylinderSurface3d cylinder, Point2d uv, int order, Span<Vector3d> partials)
    {
        var (sine, cosine) = Math.SinCos(uv.X);
        var frame = cylinder.Frame;
        var radial = frame.XAxis.Scale(cosine).Add(frame.YAxis.Scale(sine)).Scale(cylinder.Radius);
        var tangent = frame.YAxis.Scale(cosine).Subtract(frame.XAxis.Scale(sine)).Scale(cylinder.Radius);
        var axis = frame.ZAxis;
        var position = frame.Origin.Along(radial, 1).Along(axis, uv.Y);
        if (!position.IsFinite || !radial.IsFinite || !tangent.IsFinite || !axis.IsFinite || axis == default)
            return false;
        partials[0] = position.OffsetFrom(default);
        partials[StationIndex(0, 1)] = axis;
        for (var i = 1; i <= order; i++)
            partials[StationIndex(i, 0)] = (i % 4) switch
            {
                1 => tangent,
                2 => radial.Scale(-1),
                3 => tangent.Scale(-1),
                _ => radial,
            };
        return true;
    }

    private static bool ReadStationSpline(Net net, RoundStationSupport item, Point2d uv, int order, Span<Vector3d> partials)
    {
        Span<Partial> evaluated = stackalloc Partial[StationCount];
        if (!TryEvaluateStation(net, uv, item.Seed, item.SideU, item.SideV, evaluated, order))
            return false;
        for (var i = 0; i <= order; i++)
        for (var j = 0; j <= order - i; j++)
        {
            var index = StationIndex(i, j);
            partials[index] = evaluated[index].Value.ToVector();
            if (!partials[index].IsFinite)
                return false;
        }
        return true;
    }

    private static bool TryStationSystem(ReadOnlySpan<Vector3d> a, ReadOnlySpan<Vector3d> b, double firstOffset,
        double secondOffset, Point3d origin, Vector3d tangent, out StationSystem system)
    {
        system = default;
        if (!TryOffsetDifferential(a, firstOffset, origin, out var first) ||
            !TryOffsetDifferential(b, secondOffset, origin, out var second))
            return false;
        var difference = first.Center.Subtract(second.Center);
        var plane = first.Center.Dot(tangent);
        var tu = first.DerivativeU.Dot(tangent);
        var tv = first.DerivativeV.Dot(tangent);
        Span<double> matrix = [
            first.DerivativeU.X, first.DerivativeV.X, -second.DerivativeU.X, -second.DerivativeV.X,
            first.DerivativeU.Y, first.DerivativeV.Y, -second.DerivativeU.Y, -second.DerivativeV.Y,
            first.DerivativeU.Z, first.DerivativeV.Z, -second.DerivativeU.Z, -second.DerivativeV.Z,
            tu, tv, 0, 0,
        ];
        var scale = 0d;
        foreach (var value in matrix)
            scale = Math.Max(scale, Math.Abs(value));
        if (!(scale > 0 && double.IsFinite(scale) && difference.IsFinite && double.IsFinite(plane)))
            return false;

        // The factorizer's 1e-12 absolute pivot tolerance becomes SolidCore's relative 1e-13.
        for (var i = 0; i < matrix.Length; i++)
            matrix[i] = (matrix[i] / scale) * 10;
        if (LuFactorization.Create(matrix, 4, out var factors) != LinearSolveStatus.Success)
            return false;
        system = new(first, second, difference, plane, scale, factors!);
        return true;
    }

    private static bool TrySolveStationRates(StationSystem system, CurveDerivatives3d leader, Vector3d tangent,
        Vector3d firstFixedRate, Vector3d secondFixedRate, Span<double> rates, out Vector3d tangentRate)
    {
        // The tangent in the plane equation comes from dividing the guide's velocity
        // by its speed at this station, held fixed while differentiating.
        tangentRate = ScaleStationTangentDerivative(leader.FirstDerivative, leader.SecondDerivative);
        var planeRate = firstFixedRate.Subtract(leader.FirstDerivative).Dot(tangent) + system.First.Center.Dot(tangentRate);
        return system.TrySolve(firstFixedRate.Subtract(secondFixedRate), planeRate, rates);
    }

    private static Vector3d ScaleStationTangentDerivative(Vector3d velocity, Vector3d derivative)
    {
        var scale = velocity.MaximumMagnitude;
        return derivative.Divide(scale).Divide(velocity.Divide(scale).Length);
    }

    private static Vector3d ReadFootRate(ReadOnlySpan<Vector3d> partials, double u, double v) =>
        partials[StationIndex(1, 0)].Scale(u).Add(partials[StationIndex(0, 1)].Scale(v));

    private static bool TryOffsetDifferential(ReadOnlySpan<Vector3d> partials, double distance, Point3d origin,
        out OffsetDifferential offset)
    {
        offset = default;
        var du = partials[StationIndex(1, 0)];
        var dv = partials[StationIndex(0, 1)];
        var su = du.MaximumMagnitude;
        var sv = dv.MaximumMagnitude;
        if (!(su > 0 && sv > 0))
            return false;
        var u = du.Divide(su);
        var v = dv.Divide(sv);
        var cross = u.Cross(v);
        var length = cross.Length;
        if (!cross.TryNormalizeDirection(out var normal))
            return false;
        var mixed = partials[StationIndex(1, 1)];
        var crossU = partials[StationIndex(2, 0)].Divide(su).Cross(v).Add(u.Cross(mixed.Divide(sv)));
        var crossV = mixed.Divide(su).Cross(v).Add(u.Cross(partials[StationIndex(0, 2)].Divide(sv)));
        var nu = crossU.Subtract(normal.Scale(normal.Dot(crossU))).Divide(length);
        var nv = crossV.Subtract(normal.Scale(normal.Dot(crossV))).Divide(length);
        var center = partials[0].AsPoint().OffsetFrom(origin).Add(normal.Scale(distance));
        offset = new(center, du.Add(nu.Scale(distance)), dv.Add(nv.Scale(distance)), normal);
        return offset.Center.IsFinite && offset.DerivativeU.IsFinite && offset.DerivativeV.IsFinite;
    }

    private static void ValidateStationSeed(RoundStationSupport support, string name)
    {
        if (!double.IsFinite(support.Seed.X) || !double.IsFinite(support.Seed.Y) ||
            support.SideU is not (null or SplineKnotSide.Left or SplineKnotSide.Right) ||
            support.SideV is not (null or SplineKnotSide.Left or SplineKnotSide.Right) ||
            support.AnalyticExtension is { } extension && !ReferenceEquals(extension.Original, support.Support.Surface))
            throw new ArgumentException("The contact seed and sides must be valid.", name);
    }

    private readonly record struct OffsetDifferential(Vector3d Center, Vector3d DerivativeU, Vector3d DerivativeV,
        Vector3d Normal)
    {
        internal Vector3d Apply(double u, double v) => DerivativeU.Scale(u).Add(DerivativeV.Scale(v));
    }

    private readonly record struct RoundSectionRates(Vector3d[]? First, Vector3d[]? Second, double Thumbweight);

    private readonly record struct StationSystem(OffsetDifferential First, OffsetDifferential Second,
        Vector3d Difference, double PlaneResidual, double Scale, LuFactorization Factorization)
    {
        internal double MaximumResidual => Math.Max(Difference.MaximumMagnitude, Math.Abs(PlaneResidual));

        internal bool TrySolve(Span<double> solution) => TrySolve(Difference, PlaneResidual, solution);

        internal bool TrySolve(Vector3d difference, double plane, Span<double> solution)
        {
            Span<double> right = [
                -(difference.X / Scale) * 10, -(difference.Y / Scale) * 10, -(difference.Z / Scale) * 10, -(plane / Scale) * 10,
            ];
            if (Factorization.Solve(right, solution) != LinearSolveStatus.Success)
                return false;
            foreach (var value in solution)
                if (!double.IsFinite(value))
                    return false;
            return true;
        }
    }
}
