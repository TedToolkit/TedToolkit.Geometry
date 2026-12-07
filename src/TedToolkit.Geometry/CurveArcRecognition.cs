// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts is_arc_base and Curve::is_arc in curve/curve/p5.rs.

namespace TedToolkit.Geometry;

/// <summary>Recognizes circular traces by sampling bounded curves.</summary>
public static class CurveArcRecognition
{
    private const double CloseAngle = 1e-6 * (Math.PI / 180);

    /// <summary>Fits a circular arc and checks the samples against its plane and radius.</summary>
    /// <param name="curve">The source curve over its natural domain.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for plane and radius differences.</param>
    /// <param name="arc">The oriented arc on success, in radians.</param>
    /// <param name="sampleCount">The number of evenly spaced check points including the domain ends, at least three.</param>
    /// <returns>Whether the source agrees with the circular arc at the sampled parameters.</returns>
    /// <remarks>The fit uses stations at 0, 45, and 90 percent of the domain. A coincident end on the
    /// fitted circle gives one full turn. The sample check estimates agreement over the domain.</remarks>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or sample count is invalid.</exception>
    public static bool TryRecognizeCircularArc(this ICurve3d curve, double tolerance, out CircularArc3d arc, int sampleCount = 20)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (sampleCount < 3)
            throw new ArgumentOutOfRangeException(nameof(sampleCount));

        arc = default;
        if (curve is CircularArc3d circular && circular.Circle.Radius > 0 && circular.EndAngleRadians > circular.StartAngleRadians)
        {
            arc = circular;
            return true;
        }
        if (curve is Circle3d { Radius: > 0 } circle)
        {
            arc = new(circle, 0, Math.Tau);
            return true;
        }
        if (curve is Line3d or LineSegment3d or Parabola3d or Hyperbola3d)
            return false;
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainEnd > curve.DomainStart && double.IsFinite(range.Length)))
            return false;

        try
        {
            var first = curve.Evaluate(range.Min, SplineKnotSide.Right);
            var middle = curve.Evaluate(range.Evaluate(.45));
            var third = curve.Evaluate(range.Evaluate(.90));
            var startChord = middle.OffsetFrom(first).Length;
            var polyline = startChord + third.OffsetFrom(middle).Length;
            if (!(startChord >= Line3d.EffectiveZero && polyline > tolerance) || !double.IsFinite(polyline) ||
                !Circle3d.TryCreateThroughPoints(first, middle, third, out var fit) || fit.Radius > polyline / 1e-6)
                return false;

            var radius = fit.Radius;
            var end = first;
            for (var i = 1; i < sampleCount; i++)
            {
                var last = i == sampleCount - 1;
                end = curve.Evaluate(range.Evaluate(i / (sampleCount - 1d)), last ? SplineKnotSide.Left : SplineKnotSide.Right);
                var delta = end.OffsetFrom(fit.Center);
                var distance = delta.Length;
                if (!(Math.Abs(distance - fit.Radius) <= tolerance && Math.Abs(delta.Dot(fit.Frame.ZAxis)) <= tolerance))
                    return false;
                radius += (distance - radius) / (i + 1d);
            }

            var angle = GetAngle(fit.Frame, end);
            var sweep = Math.Abs(angle) < CloseAngle ? Math.Tau : angle < 0 ? angle + Math.Tau : angle;
            arc = new(new Circle3d(fit.Frame, radius), 0, sweep);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static double GetAngle(Frame3d frame, Point3d point)
    {
        var local = frame.DropToPlane(point);
        return Math.Atan2(local.Y, local.X);
    }
}
