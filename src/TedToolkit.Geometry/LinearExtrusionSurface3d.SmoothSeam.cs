// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline generator case in solidcore/src/surface/spline_seam.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class LinearExtrusionSurface3d
{
    /// <summary>Moves the U seam of a closed, tangent-continuous B-spline extrusion profile.</summary>
    /// <param name="start">The new U start strictly inside the active profile domain.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for the old profile endpoints and weighted tangent legs.</param>
    /// <param name="surface">A new extrusion with the shifted profile and original translation vector.</param>
    /// <returns>True if the clamped, closed profile permits moving the seam.</returns>
    public bool TryMoveSmoothSeam(double start, double tolerance, [NotNullWhen(true)] out LinearExtrusionSurface3d? surface)
    {
        surface = null;
        if (Profile is not BSplineCurve profile || !double.IsFinite(tolerance) || tolerance < 0 ||
            !(profile.DomainStart < start && start < profile.DomainEnd) ||
            profile.Knots[0] != profile.DomainStart || profile.Knots[^1] != profile.DomainEnd ||
            !BSplineSurface.HasSmoothClosedBoundary(profile.ControlPoints, profile.Weights, 1, tolerance))
            return false;

        try
        {
            var (lower, upper) = profile.Split(start);
            var rational = !profile.Weights.IsEmpty;
            if (upper.ControlPoints[0] != lower.ControlPoints[^1] || (rational && upper.Weights[0] != lower.Weights[^1]))
                return false;

            var knots = BSplineSurface.JoinShiftedSeamKnots(lower.Knots, upper.Knots, profile.Degree);
            var points = BSplineSurface.JoinSeamRows(upper.ControlPoints, lower.ControlPoints, 1);
            var weights = rational ? BSplineSurface.JoinSeamRows(upper.Weights, lower.Weights, 1) : [];
            surface = new(new BSplineCurve(profile.Degree, points, knots, weights), TranslationPerUnit);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException)
        {
            return false;
        }
    }
}
