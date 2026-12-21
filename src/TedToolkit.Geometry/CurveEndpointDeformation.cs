// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCurve and SmLine DeformToEndPointTargets in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Describes position and tangent targets for an endpoint of a bounded curve.</summary>
/// <param name="Position">The target position, or null to keep the existing position.</param>
/// <param name="TangentDirection">An optional finite, nonzero direction in increasing parameter order.</param>
/// <param name="AllowTangentToChange">
/// Lets a line segment follow its new chord when neither endpoint has a tangent constraint.
/// Spline deformation retains the tangent when <paramref name="TangentDirection"/> is null.
/// An explicit <paramref name="TangentDirection"/> always takes precedence.
/// </param>
public readonly record struct CurveEndpointTarget(
    Point3d? Position = null, Vector3d? TangentDirection = null, bool AllowTangentToChange = false)
{
    internal bool RequestsEdit => Position.HasValue || TangentDirection.HasValue;

    internal bool IsValid => Position is not { IsFinite: false } &&
        (TangentDirection is not { } direction || direction.TryNormalizeDirection(out _));
}

/// <summary>Endpoint deformation for bounded spatial curves.</summary>
public static class CurveEndpointDeformation
{
    /// <summary>Returns a curve with the requested endpoint positions and tangent directions.</summary>
    /// <param name="curve">A B-spline, line segment, circle, ellipse, bounded conic, or curve on a surface.</param>
    /// <param name="start">Targets at the lower end of the natural domain.</param>
    /// <param name="end">Targets at the upper end of the natural domain.</param>
    /// <returns>
    /// The input if no edits are requested, a line segment if both line tangents are free, or a deformed B-spline.
    /// When conversion is needed, the result uses the domain of the converted spline.
    /// </returns>
    /// <remarks>
    /// A curve on a surface is fitted in model space at a tolerance of 5e-6 before deformation.
    /// Use <see cref="CurveOnSurface.DeformEndpointsOnSurface"/> to move positions on the supporting surface.
    /// Spline deformation uses the native partial frame with its X axis along positive Z when a
    /// specified nonzero direction is shorter than 1e-12. An originally stationary spline endpoint
    /// retains zero speed while its higher derivatives follow the partial-frame rotation.
    /// An explicitly zero target is invalid.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="curve"/> is null.</exception>
    /// <exception cref="ArgumentException">A target or the input geometry is invalid.</exception>
    /// <exception cref="NotSupportedException">An edit was requested on an unsupported curve type.</exception>
    /// <exception cref="InvalidOperationException">A specified tangent has a nonfinite original control edge.</exception>
    /// <exception cref="ArithmeticException">The edited curve exceeds double precision.</exception>
    public static ICurve3d DeformEndpoints(this ICurve3d curve, CurveEndpointTarget start = default, CurveEndpointTarget end = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!start.RequestsEdit && !end.RequestsEdit)
            return curve;

        if (curve is LineSegment3d line && start.AllowTangentToChange && end.AllowTangentToChange &&
            start.TangentDirection is null && end.TangentDirection is null)
        {
            BSplineCurve.ValidateEndpointTargets(start, end);
            var first = start.Position ?? line.Start;
            var last = end.Position ?? line.End;
            if (!first.IsFinite || !last.IsFinite)
                throw new ArgumentException("The line endpoints must be finite.", nameof(curve));
            var length = last.OffsetFrom(first).Length;
            if (!double.IsFinite(length))
                throw new ArithmeticException("The edited line length exceeds the finite range.");
            return length < Line3d.EffectiveZero
                ? new LineSegment3d(first, first)
                : new LineSegment3d(first, last);
        }

        if (curve is CurveOnSurface trace)
        {
            BSplineCurve.ValidateEndpointTargets(start, end);
            var fitted = (BSplineCurve)trace.ApproximateAsSpline(5e-6).Curve;
            return fitted.DeformEndpoints(start, end);
        }

        var spline = curve switch
        {
            BSplineCurve current => current,
            LineSegment3d segment => segment.ToBSplineCurve(),
            Circle3d circle => circle.ToBSplineCurve(),
            CircularArc3d arc => arc.ToBSplineCurve(),
            Ellipse3d ellipse => ellipse.ToBSplineCurve(),
            EllipticalArc3d arc => arc.ToBSplineCurve(),
            Parabola3d parabola => parabola.ToBSplineCurve(),
            Hyperbola3d hyperbola => hyperbola.ToBSplineCurve(),
            _ => throw new NotSupportedException("Endpoint deformation requires a supported bounded curve."),
        };
        return spline.DeformEndpoints(start, end);
    }
}
