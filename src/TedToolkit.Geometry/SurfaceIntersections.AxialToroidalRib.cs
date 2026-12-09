// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the exact toroidal round section and affine terminal cut in SolidCore's blend/fillet_exact.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static TorusPlaneIntersection? FitInnerAxialTorusEnd(TorusFaceLabel torus, Bounds2d angles,
        PlanarSurface3d plane, Bounds2d planeDomain, bool atStart, double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return null;
        try
        {
            return new TorusPlaneSection(torus, angles, plane, planeDomain, tolerance).FitInnerAxialEnd(atStart);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private sealed partial class TorusPlaneSection
    {
        public TorusPlaneIntersection? FitInnerAxialEnd(bool atStart)
        {
            var inner = _major - _minor;
            var transverse = double.Hypot(_normal.X, _normal.Y);
            var normalRise = ((RoundedInterval)_normal.Z).TightMultiply(_minor);
            if (!(_phase == Math.PI && _tube == ConicSplineForm.QuarterTurn && inner > 0 && transverse > 0 &&
                  normalRise.IsFinite && normalRise.Magnitude <= _tolerance / 64 && _planeDomain.IsValid))
                return null;

            // The terminal plane intersects every tube latitude transversely. The tiny
            // axial component is retained in the root and enclosed over the whole tube.
            var radii = new RoundedInterval(((RoundedInterval)_major).TightSubtract(_minor).Low, _major);
            var ratio = ((RoundedInterval)_offset).TightAdd(normalRise.TightMultiply(new(0, 1)))
                .TightDivide(radii.TightMultiply(transverse));
            if (!ratio.IsFinite || ratio.Low <= -1 || ratio.High >= 1 || ratio.Low <= 0 && ratio.High >= 0)
                return null;

            var capAngle = atStart ? 0 : _sweep;
            var offsetAngle = Math.Atan2(_normal.Y, _normal.X);
            var initial = Math.Acos(_offset / (transverse * inner));
            var plus = TurnNear(offsetAngle + initial);
            var minus = TurnNear(offsetAngle - initial);
            var positiveBranch = Math.Abs(offsetAngle + initial + plus - capAngle) < Math.Abs(offsetAngle - initial + minus - capAngle);
            var turn = positiveBranch ? plus : minus;
            var sign = positiveBranch ? 1 : -1;
            var angleSlack = 8 * AngularRoundoff;
            if (angleSlack * _major > _tolerance / 8 ||
                Math.Abs(offsetAngle + sign * initial + turn - capAngle) > angleSlack)
                return null;
            var u0 = offsetAngle + sign * Math.Acos(ratio.Low) + turn;
            var u1 = offsetAngle + sign * Math.Acos(ratio.High) + turn;
            var minimum = Math.Min(u0, u1);
            var maximum = Math.Max(u0, u1);
            if (!(minimum >= -angleSlack && maximum <= _sweep + angleSlack) ||
                Math.Floor((minimum + angleSlack) / ConicSplineForm.QuarterTurn) !=
                Math.Floor((maximum - angleSlack) / ConicSplineForm.QuarterTurn))
                return null;

            // At the cylinder rail the meridian radius is stationary. Tube angle keeps
            // this terminal section regular there, including for a nontangent axial plane.
            var trace = new TorusSplineTrace();
            FitTraceSpan(trace, new(0, _tube), ReadUv);
            CommitTrace(trace);
            if (_curves is not [var section] || !CheckTubeClock(section.TorusParameters))
                return null;
            return new(_chart, [section], []);

            double TurnNear(double angle) => Math.Tau * Math.Round((capAngle - angle) / Math.Tau);

            Point2d ReadUv(double fraction)
            {
                var v = fraction * _tube;
                var (sine, cosine) = Math.SinCos(v);
                var radius = _major - _minor * cosine;
                var q = (_offset + _normal.Z * _minor * sine) / (transverse * radius);
                var u = offsetAngle + sign * Math.Acos(q) + turn;
                if (!(u >= -angleSlack && u <= _sweep + angleSlack))
                    throw new ArithmeticException("The axial torus end leaves the held sweep.");
                return new(ToParameter(Math.Clamp(u, 0, _sweep), true), ToParameter(v, false));
            }

            bool CheckTubeClock(BSplineCurve trim)
            {
                var bounds = _chart.ModeledDomain;
                if (trim.ControlPoints[0].Y != bounds.V.Min || trim.ControlPoints[^1].Y != bounds.V.Max)
                    return false;
                var previous = bounds.V.Min;
                foreach (var point in trim.ControlPoints)
                {
                    if (!(point.Y >= previous && point.Y <= bounds.V.Max && point.X >= bounds.U.Min && point.X <= bounds.U.Max))
                        return false;
                    previous = point.Y;
                }
                return true;
            }
        }
    }
}
