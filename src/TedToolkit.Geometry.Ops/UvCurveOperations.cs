// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The joint turn adapts solidcore-ops/src/joint_turn.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Operations on portable curves in a surface parameter chart.</summary>
public static class UvCurveOperations
{
    /// <summary>Measures the unsigned turn between incoming and outgoing planar curve directions.</summary>
    /// <param name="before">The incoming direction at the end of the first curve.</param>
    /// <param name="after">The outgoing direction at the start of the second curve.</param>
    /// <param name="radians">The turn in [0, π] on success or zero.</param>
    /// <returns>True when both directions admit an angle. Straight continuation gives zero.</returns>
    public static bool TryGetJointTurn(Coordinate2 before, Coordinate2 after, out double radians) =>
        new Vector2d(before.X, before.Y).TryGetAngleTo(new(after.X, after.Y), out radians);

    /// <summary>Prepares a portable UV spline once for repeated flux interval and derivative queries.</summary>
    /// <param name="curve">The portable UV spline.</param>
    /// <returns>A reusable evaluator in the original parameter chart.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The record is invalid.</exception>
    /// <exception cref="NotSupportedException">The record kind has no kernel representation.</exception>
    public static PreparedUvFluxCurve PrepareFluxCurve(UvCurveRecord curve) => new(UvCurveConverter.ToKernel(curve));

    /// <summary>Partitions the active interval of a portable UV spline for a face flux integral.</summary>
    /// <param name="curve">The portable polynomial or homogeneous spline.</param>
    /// <returns>At most 64 increasing intervals, as defined by <see cref="UvCurveIntegration.GetFluxIntervals"/>.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The curve data is invalid.</exception>
    /// <exception cref="NotSupportedException">The record kind has no kernel representation.</exception>
    public static ParameterInterval[] GetFluxIntervals(UvCurveRecord curve) =>
        UvCurveConverter.ToKernel(curve).GetFluxIntervals();
}
