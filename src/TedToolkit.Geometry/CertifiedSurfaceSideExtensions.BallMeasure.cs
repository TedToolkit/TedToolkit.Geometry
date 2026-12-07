// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the locally measured circle and its proof in surface/extend/ball.rs and surface/extend/measure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CertifiedSurfaceExtensions
{
    private const double BallMeasureRoundoff = 1.1102230246251565e-16;

    private static bool EncloseCircle(BSplineSurface surface, Point2d other, Point2d middle, Point2d joint, Point2d tip,
        Point3d origin, Vector3d axis, double angleHint, double construction, out Interval length)
    {
        length = default;
        var x0 = surface.EncloseBallPoint(other, origin);
        var x1 = surface.EncloseBallPoint(middle, origin);
        var x2 = surface.EncloseBallPoint(joint, origin);
        var x3 = surface.EncloseBallPoint(tip, origin);
        var plane = (x1 - x0).Cross(x2 - x1);
        var norm = plane.Length();
        if (!(norm.Low > 0 && norm.IsFinite))
            return false;
        var normal = plane / norm;
        if (!(Dot(normal, new(axis)).Low > 0))
            return false;

        var center = normal * Dot(normal, x2);
        var u0 = x2 - center;
        var u1 = x3 - center;
        var radius = u0.ScaledLength();
        var sine = Dot(normal, u0.Cross(u1));
        var cosine = Dot(u0, u1);
        if (!radius.IsFinite || !(radius.Low > 0))
            return false;

        var hasAngle = TryEncloseAngle(cosine, sine, angleHint, out var angle);
        var hasChord = TryEncloseChordAngle(u0, u1, normal, radius, sine, out var chordAngle);
        if (!hasAngle && !hasChord)
            return false;
        if (!hasAngle)
            angle = chordAngle;
        else if (hasChord)
            angle = new(Math.Max(angle.Low, chordAngle.Low), Math.Min(angle.High, chordAngle.High));
        if (!angle.IsFinite)
            return false;

        // The sphere equation is checked on the complete result. Its section must also
        // lie in one plane, which is checked on the projected isocurve controls.
        var local = surface.InBallFrame(origin);
        var isocurve = joint.Y == tip.Y ? local.CreateIsoCurveAtV(joint.Y) : local.CreateIsoCurveAtU(joint.X);
        var height = Dot(new(axis), x2);
        var size = origin.MaximumMagnitude + x2.Length().High + x3.Length().High;
        var arithmetic = (32 + 12 * (surface.DegreeU + surface.DegreeV)) * BallMeasureRoundoff * size;
        var tolerance = arithmetic + 4 * construction;
        if (!double.IsFinite(tolerance))
            return false;
        foreach (var control in isocurve.ControlPoints)
        {
            var residual = Dot(new(axis), new(control)).TightSubtract(height);
            if (!(residual.Magnitude <= tolerance))
                return false;
        }

        var bounds = radius.TightMultiply(angle);
        length = new(Math.Max(0, bounds.TightSubtract(4 * construction).Low),
            bounds.TightAdd(4 * construction).High);
        return length.IsFinite && length.High > 0;
    }

    private static bool TryEncloseChordAngle(RoundedVector3d from, RoundedVector3d to, RoundedVector3d normal,
        Interval fromRadius, Interval sine, out Interval angle)
    {
        angle = default;
        // The endpoints can be displaced slightly off the stored circle. Project
        // into its plane and normalize before taking the chord of the unit circle.
        var projected = to - normal * Dot(normal, to);
        var toRadius = projected.ScaledLength();
        if (!(toRadius.Low > 0) || !toRadius.IsFinite)
            return false;
        var chord = (from / fromRadius - projected / toRadius).ScaledLength();
        bool? longArc = sine.High < 0 ? true : sine.Low > 0 ? false : null;
        return CertifiedCircularArcLength.TryEnclose(chord, 1, longArc, out angle);
    }

    private static bool TryEncloseAngle(Interval x, Interval y, double reference, out Interval angle)
    {
        angle = default;
        if (!x.IsFinite || !y.IsFinite)
            return false;
        var a = double.Lerp(x.Low, x.High, .5);
        var b = double.Lerp(y.Low, y.High, .5);
        var norm = double.Hypot(a, b);
        var error = Math.BitIncrement(double.Hypot(x.TightSubtract(a).Magnitude, y.TightSubtract(b).Magnitude));
        if (!(norm > error && double.IsFinite(norm)))
            return false;
        var middle = Math.Atan2(b, a);
        middle += Math.Tau * Math.Round((reference - middle) / Math.Tau);
        var width = Math.Asin(error / Math.BitDecrement(norm)) + 8 * BallMeasureRoundoff * (Math.Abs(middle) + 1);
        angle = Interval.Outward(middle - width, middle + width);
        return angle.IsFinite;
    }

    private static Interval Dot(RoundedVector3d a, RoundedVector3d b) =>
        a.X.TightMultiply(b.X).TightAdd(a.Y.TightMultiply(b.Y)).TightAdd(a.Z.TightMultiply(b.Z));
}
