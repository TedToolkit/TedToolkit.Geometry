// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the companion UV edits in nurbs/b_spline_curve_n_lib.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents the spatial and UV splines after a synchronized intersection edit.</summary>
/// <param name="Curve">The edited model-space spline.</param>
/// <param name="FirstTrace">The edited curve on the first support.</param>
/// <param name="SecondTrace">The edited curve on the second support.</param>
/// <param name="Parameter">The common station used to interpolate the target.</param>
public sealed record SplineSectionInterpolation(BSplineCurve Curve, CurveOnSurface FirstTrace, CurveOnSurface SecondTrace,
    double Parameter);

public static partial class SurfaceIntersections
{
    /// <summary>Locally edits a cubic intersection spline and both UV curves through a common point.</summary>
    /// <param name="curve">The piecewise Bézier cubic model-space curve.</param>
    /// <param name="first">The first curve on a support, with the same degree and knots as the model-space curve.</param>
    /// <param name="second">The second curve on a support, with the same degree and knots as the model-space curve.</param>
    /// <param name="target">The finite point and its UV coordinates on the two supports.</param>
    /// <param name="parameter">The finite proposed curve station.</param>
    /// <param name="result">The three edited splines on success, or null.</param>
    /// <param name="tangent">The spatial tangent direction, or null to use the curve's current direction.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for the target and the retained span endpoints.</param>
    /// <param name="minimumSpanFraction">The finite fraction of a source span used to avoid creating a short span.</param>
    /// <returns>True if all three curves admit the same local edit.</returns>
    /// <remarks>All three curves use one knot schedule. The target and retained endpoints are checked on both supports.
    /// Use a separate lift check when the edited span interiors need a model-space error bound.</remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The target point, station, tangent, tolerance, or span fraction is invalid.</exception>
    public static bool TrySetSplineSectionThroughPoint(BSplineCurve curve, CurveOnSurface first, CurveOnSurface second,
        SurfaceIntersectionSample target, double parameter, [NotNullWhen(true)] out SplineSectionInterpolation? result,
        Vector3d? tangent = null, double tolerance = 1e-8, double minimumSpanFraction = .001)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        BSplineCurve.ValidateIntersectionEdit(target.Point, parameter, tangent, minimumSpanFraction);
        result = null;
        if (!Matches(first.ParameterCurve) || !Matches(second.ParameterCurve) ||
            !curve.TryPlanIntersectionEdit(target.Point, parameter, tangent, minimumSpanFraction, out var edit))
            return false;

        try
        {
            if (!ReadParameterEdit(first, target.FirstParameters, edit, tolerance, out var a) ||
                !ReadParameterEdit(second, target.SecondParameters, edit, tolerance, out var b) ||
                !curve.TryApplyIntersectionEdit(edit, edit.Stations, out var spatial))
                return false;
            result = new(spatial, new(first.Surface, a, first.SurfaceDomain), new(second.Surface, b, second.SurfaceDomain),
                edit.Parameter);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }

        bool Matches(BSplineCurve uv) => uv.Degree == curve.Degree && uv.Knots.SequenceEqual(curve.Knots);
    }

    private static bool ReadParameterEdit(CurveOnSurface trace, Point2d target, BSplineCurve.IntersectionCurveEdit edit,
        double tolerance, out BSplineCurve curve)
    {
        curve = trace.ParameterCurve;
        var surface = trace.Surface;
        var chart = trace.SurfaceDomain;
        Span<BSplineCurve.IntersectionEditStation> stations = stackalloc BSplineCurve.IntersectionEditStation[edit.Stations.Length];
        for (var i = 0; i < stations.Length; i++)
        {
            var station = edit.Stations[i];
            var isTarget = i == edit.TargetIndex;
            var uv = isTarget ? target : chart.Clamp(trace.EvaluateUv(station.OriginalParameter, station.Side));
            if (!chart.Contains(uv))
                return false;
            var jet = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            if (!(jet.Point.OffsetFrom(station.Point).Length <= tolerance))
            {
                if (isTarget || !surface.TryDropPointFromSeed(station.Point, chart, uv, out var drop) ||
                    !(drop.Distance <= tolerance))
                    return false;
                uv = drop.Parameters;
                jet = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            }

            if (!PlanarGeometry.TryDecomposeVector(jet.DerivativeU, jet.DerivativeV, station.Tangent, out var projected))
                return false;
            var direction = new Vector3d(projected.X, projected.Y, 0);
            if (direction.TryNormalizeDirection(out var unit))
                direction = unit;
            stations[i] = station with { Point = new(uv.X, uv.Y, 0), Tangent = direction };
        }
        return curve.TryApplyIntersectionEdit(edit, stations, out curve);
    }
}
