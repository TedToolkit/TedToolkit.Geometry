namespace TedToolkit.Geometry;

/// <summary>Specifies what a curve refit preserves at both domain endpoints.</summary>
public enum CurveRefitEndpointConstraint
{
    /// <summary>Allows both positions and derivatives to change.</summary>
    None,

    /// <summary>Preserves both endpoint positions.</summary>
    Position,

    /// <summary>Preserves both positions and oriented tangent directions. A zero derivative stays zero.</summary>
    TangentDirection,

    /// <summary>Preserves both positions and the full first derivatives.</summary>
    FirstDerivative,
}

/// <summary>Controls endpoint constraints and the fairing schedule for a curve refit.</summary>
/// <param name="Endpoints">The geometry to preserve at each endpoint.</param>
/// <param name="InitialLengthPenalty">The finite, nonnegative length penalty at the first iteration.</param>
/// <param name="FinalLengthPenalty">The finite, nonnegative length penalty after the first forty updates.</param>
/// <param name="InitialBendingPenalty">The finite, nonnegative bending penalty at the first iteration.</param>
/// <param name="FinalBendingPenalty">The finite, nonnegative bending penalty after the first forty updates.</param>
/// <remarks>Penalties apply to polynomial cubic curves. The iteration linearly blends the initial and final values.</remarks>
public sealed record CurveRefitOptions(
    CurveRefitEndpointConstraint Endpoints = CurveRefitEndpointConstraint.None,
    double InitialLengthPenalty = 0,
    double FinalLengthPenalty = 0,
    double InitialBendingPenalty = .0001,
    double FinalBendingPenalty = .000008);

/// <summary>Fixes a point at a particular parameter during a curve refit.</summary>
/// <param name="Parameter">The parameter to hold. If null, uses the closest parameter on the original curve.</param>
/// <param name="PointIndex">The index of a point to interpolate. If null, preserves the original position.</param>
/// <remarks>
/// Supply at least one value. A specified interior knot uses its right side.
/// When only the point index is supplied, the closest solution determines both the parameter and its side.
/// </remarks>
public readonly record struct CurveRefitConstraint(double? Parameter = null, int? PointIndex = null);
