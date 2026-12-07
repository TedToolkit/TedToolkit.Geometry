// Adapts the circular branch of SolidCore's blend/fillet_section/definition.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A rolling-ball surface evaluated from its two contacts and a rational circular section.</summary>
/// <remarks>U preserves the leader's parameter and V runs from the first support to the second.
/// The leader, seeds, and supports must remain stable while retained.</remarks>
public sealed class CircularRoundSurface3d : ProceduralBlendDefinition3d
{
    internal CircularRoundSurface3d(RollingBallSupport first, RollingBallSupport second, ICurve3d leader,
        ICurve2d firstSeed, ICurve2d secondSeed, ParameterInterval u, BSplineCurve? radiusLaw, double tolerance)
        : base(first, second, leader, firstSeed, secondSeed, u, tolerance)
    {
        RadiusLaw = radiusLaw;
        PlanarRound = radiusLaw is null ? PlanarRoundChart.CreateCircular(first, second, leader) ??
            CylindricalRoundSpine.Create(first, second, leader, firstSeed, secondSeed) :
            PlanarRoundChart.CreateAffineRadius(first, second, leader, radiusLaw, u);
        if (radiusLaw is not null && PlanarRound is null)
            CylindricalSpine = CylindricalRoundSpine.ReadGeometry(first, second, leader, firstSeed, secondSeed);
    }

    internal override PlanarRoundChart? PlanarRound { get; }
    internal CylindricalRoundSpine.Geometry? CylindricalSpine { get; }

    /// <summary>Gets the spline whose X coordinate is the radius at U, or null for a constant radius.</summary>
    public BSplineCurve? RadiusLaw { get; }

    /// <summary>Builds and certifies the rational spline form between planes with a straight leader and a smooth radius law.</summary>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The definition and its certified spline form in the authored parameters on success.</param>
    /// <returns>True when the construction has a representable spline form and the deviation is proved.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The requested deviation is nonpositive or nonfinite.</exception>
    public bool TryCreatePlanarSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryCreatePlanarSplineForm(Domain.U, maximumDeviation, out surface);

    /// <summary>Builds and certifies the spline form of a straight-leader circular round.</summary>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The form and definition in the authored parameters on success.</param>
    /// <remarks>Supports two planes, a plane parallel to a cylinder, or two parallel cylinders.
    /// Each cylindrical support requires a constant angular seed to select the intersection branch.
    /// A spline radius law requires a positive regular envelope and a continuous radius and slope.
    /// Spline supports require smooth contact cells and seed curves that select a unique regular solution.</remarks>
    /// <returns>True when the spline form is representable and the deviation is proved.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The requested deviation is nonpositive or nonfinite.</exception>
    public bool TryCreateStraightSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryCreateStraightSplineForm(Domain.U, maximumDeviation, out surface);

    /// <summary>Builds and certifies the rational spline over an interval with a continuous radius and slope.</summary>
    /// <param name="leaderInterval">The positive-width interval within the definition's leader domain.</param>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The clipped form and its definition in the authored parameters on success.</param>
    /// <returns>True when the clipped form is representable and the deviation is proved.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval or the deviation is outside its valid range.</exception>
    public bool TryCreatePlanarSplineForm(ParameterInterval leaderInterval, double maximumDeviation,
        [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryCreateStraightSplineForm(leaderInterval, maximumDeviation, out surface);

    /// <inheritdoc cref="TryCreatePlanarSplineForm(ParameterInterval, double, out ProceduralBlendSurface3d)"/>
    public bool TryCreateStraightSplineForm(ParameterInterval leaderInterval, double maximumDeviation,
        [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryBuildSplineForm(leaderInterval, maximumDeviation, requireStraightLeader: true, out surface);

    /// <summary>Builds and certifies a rational spline form over the definition's full domain.</summary>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The certified spline and its definition on success.</param>
    /// <returns>True when the spline form is representable and the deviation is proved.</returns>
    /// <remarks>Certification on spline support cells uses polynomial or rational B-spline UV seeds and regular solved contacts. Curved spline leaders
    /// require a continuous tangent for constant-radius rounds and a continuous second derivative for radius-law rounds.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The requested deviation is nonpositive or nonfinite.</exception>
    public bool TryCreateSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryCreateSplineForm(Domain.U, maximumDeviation, out surface);

    /// <summary>Builds and certifies a rational spline form over a clipped leader interval.</summary>
    /// <param name="leaderInterval">The positive-width interval within the definition's leader domain.</param>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The clipped form and its definition on success.</param>
    /// <returns>True when the clipped form is representable and the deviation is proved.</returns>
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
        var chart = ReadPlanarRound(leaderInterval);
        return chart is not null
            ? PlanarRoundChart.TryCreateForm(this, new(leaderInterval, Domain.V), chart, maximumDeviation, out surface)
            : RoundSpanChart.TryBuildForm(this, leaderInterval, maximumDeviation, out surface);
    }

    internal PlanarRoundChart? ReadPlanarRound(ParameterInterval range) =>
        PlanarRound ?? (RadiusLaw is { } law ? PlanarRoundChart.CreateAffineRadius(First, Second, Leader, law, range) : null);

    /// <inheritdoc/>
    public override Point3d Evaluate(double u, double v, SplineKnotSide side) =>
        ExactRoundBuilder.EvaluateCircularDefinition(this, u, v, side, includePartials: false).Point;

    /// <inheritdoc/>
    public override (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide side) =>
        ExactRoundBuilder.EvaluateCircularDefinition(this, u, v, side, includePartials: true);
}
