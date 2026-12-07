// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_analytic_curve in nurbs/b_spline_curve/p2.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Recovers a line or circular arc covering the selected part of the spline.</summary>
    /// <param name="geometry">The oriented line segment or circular arc on success, in its own parameterization.</param>
    /// <param name="interval">The source parameter interval, or null for the whole active domain.</param>
    /// <returns>Whether the line or circular arc was recovered.</returns>
    /// <remarks>Line detection requires a two-control linear spline with uniform motion. Circle detection
    /// requires a rational quadratic with a consistent underlying circle and directed sweep across its spans.
    /// The result describes the same oriented points. Use the spline for evaluation at source parameters.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The source interval lies outside the active domain or has no finite positive width.</exception>
    public bool TryGetAnalyticGeometry([NotNullWhen(true)] out ICurve3d? geometry, ParameterInterval? interval = null)
    {
        geometry = null;
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var range = interval ?? domain;
        if (!(domain.Min <= range.Min && range.Max <= domain.Max && range.Length > 0 && double.IsFinite(range.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));

        if (Degree != 2 && (Degree != 1 || _controlPoints.Length != 2))
            return false;
        try
        {
            var tolerance = Line3d.EffectiveZero * (1 + Evaluate(range.Evaluate(.456789)).MaximumMagnitude);
            var first = Evaluate(range.Min, SplineKnotSide.Right);
            var last = Evaluate(range.Max, SplineKnotSide.Left);
            if (Degree == 1)
            {
                // SolidCore validates the entire line against the requested interval at both ends.
                if (first.OffsetFrom(Evaluate(DomainStart)).Length > tolerance ||
                    last.OffsetFrom(Evaluate(DomainEnd)).Length > tolerance || !HasUniformLinearSamples() ||
                    first.OffsetFrom(last).Length < tolerance)
                    return false;
                geometry = new LineSegment3d(first, last);
                return true;
            }

            if (_weights.Length == 0 || !this.TryRecognizeCircularArc(tolerance, out var candidate))
                return false;
            var selected = range == domain ? this : Extract(range);
            var circle = candidate.Circle;
            if (!HomogeneousBSplineCurve.TryMeasureConicSweep(this, circle.Frame, circle.Radius, circle.Radius, out var sweep))
                return false;
            if (range != domain && !HomogeneousBSplineCurve.TryMeasureConicSweep(selected, circle.Frame,
                circle.Radius, circle.Radius, out sweep))
                return false;

            var radial = first.OffsetFrom(circle.Center);
            if (!Frame3d.TryCreateFromStep(circle.Center, circle.Frame.ZAxis, radial, out var frame))
                return false;
            if (!(sweep > 0) || sweep > Math.Tau + 1e-9 * Math.PI / 180)
                return false;
            const double turnRoundoff = 64 * 2.220446049250313e-16;
            sweep = Math.Abs(sweep - Math.Tau) <= turnRoundoff ? Math.Tau : Math.Min(sweep, Math.Tau);
            var oriented = new Circle3d(frame, circle.Radius);
            if (oriented.Evaluate(0).OffsetFrom(first).Length > tolerance || oriented.Evaluate(sweep).OffsetFrom(last).Length > tolerance)
                return false;
            geometry = new CircularArc3d(oriented, 0, sweep);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
