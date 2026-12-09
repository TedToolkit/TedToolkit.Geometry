// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts remove_knot_max_err in SolidCore's nurbs/crv_tool/p1.rs.

using ProjectiveControl = TedToolkit.Geometry.HomogeneousBSplineCurve.ProjectiveControl;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Estimates the local control residual for removing one copy of an interior knot.</summary>
    /// <param name="parameter">The exact value of an existing knot strictly inside the active domain.</param>
    /// <returns>The distance between the recovered controls or between the original and reconstructed middle control.</returns>
    /// <remarks>
    /// Polynomial curves use Cartesian distance. Rational curves use the four-dimensional distance
    /// in the authored weighted coordinates and weight. A common weight scale also scales the residual.
    /// The curve remains unchanged. Use <see cref="RemoveKnot"/> to test a model-space removal tolerance.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="parameter"/> is outside the open active domain.</exception>
    /// <exception cref="ArgumentException"><paramref name="parameter"/> is inside the domain and does not name a knot.</exception>
    /// <exception cref="ArithmeticException">The residual exceeds the finite double range.</exception>
    public double EstimateKnotRemovalResidual(double parameter)
    {
        if (!(DomainStart < parameter && parameter < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The knot must be strictly inside the curve domain.");
        var span = SplineBasis.FindSpan(_knots, Degree, parameter);
        if (_knots[span] != parameter)
            throw new ArgumentException("The selected parameter must be an existing knot.", nameof(parameter));

        var first = span - Degree;
        var last = span - SplineKnots.CountCopiesEndingAt(_knots, parameter, span);
        var offset = first - 1;
        var length = last - offset + 2;
        Span<ProjectiveControl> controls = length <= 32 ? stackalloc ProjectiveControl[length] : new ProjectiveControl[length];
        Span<ProjectiveControl> work = length <= 32 ? stackalloc ProjectiveControl[length] : new ProjectiveControl[length];
        for (var i = 0; i < length; i++)
        {
            var point = _controlPoints[offset + i];
            var value = new ProjectiveControl(ScaledNumber.From(point.X), ScaledNumber.From(point.Y), ScaledNumber.From(point.Z),
                ScaledNumber.From(1));
            controls[i] = _weights.Length == 0 ? value : value.Scale(ScaledNumber.From(_weights[offset + i]));
        }
        return SplineControlNet.EstimateKnotRemovalResidual(_knots, Degree, parameter, first, last, controls, work);
    }
}
