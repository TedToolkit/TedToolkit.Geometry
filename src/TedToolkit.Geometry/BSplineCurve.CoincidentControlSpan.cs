// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts has_internal_pole in nurbs/b_spline_curve/p3.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Finds the first nonempty knot span whose control points coincide within a distance.</summary>
    /// <param name="tolerance">The maximum distance from the span's first control, in model units.</param>
    /// <param name="cancellationToken">Cancels the control-net scan.</param>
    /// <returns>The span interval, or null when no span matches or the whole curve is point-sized.</returns>
    /// <remarks>A zero tolerance uses the default zone tolerance of 10⁻⁵.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public ParameterInterval? FindCoincidentControlSpan(double tolerance = 1e-5, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (tolerance == 0)
            tolerance = 1e-5;
        var bounds = ReadSplineValidationControlBounds(cancellationToken);
        if (bounds.MaximumLength <= Math.Max(tolerance, KnotValidationZero * (1 + bounds.MaximumMagnitude)))
            return null;

        for (var span = Degree; span < _controlPoints.Length; span++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (_knots[span] == _knots[span + 1])
                continue;
            var first = span - Degree;
            var anchor = _controlPoints[first];
            var next = first + 1;
            while (next <= span && _controlPoints[next].OffsetFrom(anchor).Length <= tolerance)
                next++;
            if (next > span)
                return new(_knots[span], _knots[span + 1]);
        }
        return null;
    }
}
