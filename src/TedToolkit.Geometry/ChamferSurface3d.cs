// Adapts the chord branch of SolidCore's blend/fillet_section/definition.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A ruled chamfer whose rails are evaluated as the two contacts of signed offset surfaces.</summary>
/// <remarks>U follows the leader in its authored parameter and V runs linearly from the first contact to the second.
/// The supports, leader, and seed curves must remain stable while retained.</remarks>
public sealed class ChamferSurface3d : ProceduralBlendDefinition3d
{
    internal ChamferSurface3d(RollingBallSupport first, RollingBallSupport second, ICurve3d leader, ICurve2d firstSeed,
        ICurve2d secondSeed, ExactChamfer sizes, ParameterInterval u, double tolerance)
        : base(first, second, leader, firstSeed, secondSeed, u, tolerance)
    {
        Sizes = sizes;
        PlanarChart = PlanarChamferChart.Create(first, second, leader);
        if (PlanarChart is null)
            PlanarRound = CylindricalRoundSpine.Create(first, second, leader, firstSeed, secondSeed, order: 0);
    }

    internal PlanarChamferChart? PlanarChart { get; }
    internal override PlanarRoundChart? PlanarRound { get; }

    /// <summary>Gets the authored sizes at the reference wedge angle.</summary>
    public ExactChamfer Sizes { get; }

    /// <summary>Builds and certifies a bilinear spline form for this chamfer.</summary>
    /// <param name="maximumDeviation">The positive finite model-space error to prove.</param>
    /// <param name="surface">The certified spline and definition in the authored parameters on success.</param>
    /// <returns>True when the form is representable and the deviation is proved.</returns>
    /// <remarks>Requires a straight leader and either two planes, or a cylinder paired with a parallel plane or cylinder.
    /// Each cylindrical support requires a constant angular seed to select the intersection branch.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The requested deviation is nonpositive or nonfinite.</exception>
    public bool TryCreateStraightSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        PlanarRoundChart.TryCreateForm(this, Domain, PlanarChart?.ToSplineChart() ?? PlanarRound, maximumDeviation, out surface);

    /// <summary>Builds and certifies a spline form in the authored chart.</summary>
    /// <param name="maximumDeviation">The finite positive model-space error to prove.</param>
    /// <param name="surface">The certified form and its definition on success.</param>
    /// <returns>True when the form is representable and the deviation is proved.</returns>
    /// <remarks>Each section is a straight chord. Smooth support cells and regular spline leaders are supported.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The requested deviation is invalid.</exception>
    public bool TryCreateSplineForm(double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface) =>
        TryCreateSplineForm(Domain.U, maximumDeviation, out surface);

    /// <summary>Builds and certifies a spline form over a clipped leader interval.</summary>
    /// <param name="leaderInterval">The positive-width interval in the authored leader chart.</param>
    /// <param name="maximumDeviation">The finite positive model-space error to prove.</param>
    /// <param name="surface">The clipped form and its definition on success.</param>
    /// <returns>True when the form is representable and the deviation is proved.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval or deviation is invalid.</exception>
    public bool TryCreateSplineForm(ParameterInterval leaderInterval, double maximumDeviation,
        [NotNullWhen(true)] out ProceduralBlendSurface3d? surface)
    {
        if (!Domain.U.Contains(leaderInterval.Min) || !Domain.U.Contains(leaderInterval.Max) || !(leaderInterval.Length > 0))
            throw new ArgumentOutOfRangeException(nameof(leaderInterval));
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        var chart = PlanarChart?.ToSplineChart() ?? PlanarRound;
        return chart is null
            ? RoundSpanChart.TryBuildForm(this, leaderInterval, maximumDeviation, out surface)
            : PlanarRoundChart.TryCreateForm(this, new(leaderInterval, Domain.V), chart, maximumDeviation, out surface);
    }

    /// <inheritdoc/>
    public override Point3d Evaluate(double u, double v, SplineKnotSide side) =>
        ExactRoundBuilder.EvaluateChamferDefinition(this, u, v, side, includePartials: false).Point;

    /// <inheritdoc/>
    public override (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide side) =>
        ExactRoundBuilder.EvaluateChamferDefinition(this, u, v, side, includePartials: true);
}
