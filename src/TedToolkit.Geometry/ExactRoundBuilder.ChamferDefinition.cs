// Adapts the chord branch of SolidCore's blend/fillet_section/definition.rs. See NOTICE.

using static TedToolkit.Geometry.CertifiedSplinePartials;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Creates a chamfer definition whose section is the chord of two solved support contacts.</summary>
    /// <param name="first">The first planar, cylindrical, spline, or certified ball support.</param>
    /// <param name="second">The second planar, cylindrical, spline, or certified ball support.</param>
    /// <param name="leader">The regular guide defining the station plane at each U parameter.</param>
    /// <param name="firstSeed">The initial contact UV curve on the first support, in the leader's parameter.</param>
    /// <param name="secondSeed">The initial contact UV curve on the second support, in the leader's parameter.</param>
    /// <param name="sizes">The requested sizes and the reference wedge used to compute the two normal offsets.</param>
    /// <param name="reverseFirstNormal">Whether the first offset follows the reverse chart normal.</param>
    /// <param name="reverseSecondNormal">Whether the second offset follows the reverse chart normal.</param>
    /// <param name="tolerance">The finite positive contact tolerance in model units.</param>
    /// <returns>The definition evaluated over the common range of the leader and seed curves.</returns>
    /// <remarks>The pair of normal offsets is fixed along U. Setbacks can vary where the supports curve.</remarks>
    /// <exception cref="ArgumentNullException">A support, leader, seed, or the sizes are null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The curves have no finite common interval of positive width.</exception>
    /// <exception cref="InvalidOperationException">The sizes or wedge are invalid or yield a nonpositive or nonfinite offset.</exception>
    /// <exception cref="NotSupportedException">A support or size type is unsupported.</exception>
    public static ChamferSurface3d CreateChamferSurface(ISurface3d first, ISurface3d second, ICurve3d leader,
        ICurve2d firstSeed, ICurve2d secondSeed, ExactChamfer sizes, bool reverseFirstNormal = false,
        bool reverseSecondNormal = false, double tolerance = 1e-9)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(sizes);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var (firstOffset, secondOffset) = sizes.GetNormalOffsets();
        var a = new RollingBallSupport(first, reverseFirstNormal ? -firstOffset : firstOffset);
        var b = new RollingBallSupport(second, reverseSecondNormal ? -secondOffset : secondOffset);
        var domain = ReadRoundDefinitionDomain(a, b, leader, firstSeed, secondSeed);
        return new(a, b, leader, firstSeed, secondSeed, sizes, domain, tolerance);
    }

    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateChamferDefinition(
        ChamferSurface3d definition, double u, double v, SplineKnotSide side, bool includePartials, bool continueSection = false)
    {
        side = ReadRoundDefinitionSide(definition.Domain, u, continueSection && double.IsFinite(v) ? Math.Clamp(v, 0, 1) : v, side);
        if (definition.PlanarChart is { } planar)
            return planar.Evaluate(u, v);
        if (definition.PlanarRound is { } cylindrical)
            return cylindrical.Evaluate(u, v, includePartials);
        var leader = definition.Leader.EvaluateJet(u, side);
        if (!leader.Position.IsFinite || !leader.FirstDerivative.TryNormalizeDirection(out var tangent))
            throw new ArithmeticException("The leader has no regular tangent at this station.");
        var first = ReadDefinitionSeed(definition.First, definition.FirstSeed, u, side, includePartials ? 2 : 1);
        var second = ReadDefinitionSeed(definition.Second, definition.SecondSeed, u, side, includePartials ? 2 : 1);
        Span<Vector3d> a = stackalloc Vector3d[StationCount];
        Span<Vector3d> b = stackalloc Vector3d[StationCount];
        if (!TrySolveStationContacts(first, second, leader.Position, tangent, definition.Tolerance, 2, a, b,
            out _, out _, out var system))
            throw new ArithmeticException("The chamfer contacts could not be solved at this station.");

        var point = (a[0].Scale(1 - v).Add(b[0].Scale(v))).AsPoint();
        if (!point.IsFinite)
            throw new ArithmeticException("The chamfer point exceeds the finite range.");
        if (!includePartials)
            return (point, default, default);

        Span<double> rates = stackalloc double[4];
        if (!TrySolveStationRates(system, leader, tangent, default, default, rates, out _))
            throw new ArithmeticException("The chamfer contact rates could not be solved.");
        var along = ReadFootRate(a, rates[0], rates[1]).Scale(1 - v).Add(ReadFootRate(b, rates[2], rates[3]).Scale(v));
        var across = b[0].Subtract(a[0]);
        if (!along.IsFinite || !across.IsFinite)
            throw new ArithmeticException("The chamfer partials exceed the finite range.");
        return (point, along, across);
    }
}
