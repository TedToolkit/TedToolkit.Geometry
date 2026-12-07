// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent end rib construction in SolidCore's blend/fillet_geom/tangent_end_rib.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static TorusPlaneIntersectionCurve FitExtendedTangentTorusEnd(CircularRoundPatch round, Point3d vertex,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance)
    {
        var label = round.SurfaceLabel;
        var frame = label.Frame;
        var phase = label.TubeStartRadians;
        var forward = frame.XAxis.Scale(-Math.Sin(phase)).Add(frame.ZAxis.Scale(Math.Cos(phase)));
        var reverseTube = round.Section.Circle.Frame.YAxis.Dot(forward) < 0;
        var width = round.Section.EndAngleRadians;
        var sweep = round.Centerline.EndAngleRadians;
        var domain = new Bounds2d(0, reverseTube ? -width : 0, sweep, reverseTube ? 0 : width);
        var section = new TorusPlaneSection(label, domain, plane, planeDomain, tolerance, useOwnArcs: true);
        return section.FitExtendedEnd(vertex, reverseTube);
    }

    private sealed partial class TorusPlaneSection
    {
        public TorusPlaneIntersectionCurve FitExtendedEnd(Point3d vertex, bool reverseTube)
        {
            var local = _frame.ToLocal(vertex);
            var anchor = Math.Atan2(local.Y, local.X);
            if (anchor < 0)
                anchor += Math.Tau;
            var wallAngle = reverseTube ? 0 : _tube;
            var wallPhase = _phase + wallAngle;
            var (sinWall, cosWall) = Math.SinCos(wallPhase);
            var radial = new Vector3d(Math.Cos(anchor), Math.Sin(anchor), 0);
            var transverse = radial.Dot(_normal);
            var wallRadius = _major + _minor * cosWall;
            var wall = radial.Scale(wallRadius).Add(new(0, 0, _minor * sinWall));
            var wallNormal = radial.Scale(cosWall).Add(new(0, 0, sinWall));
            var capSense = Math.CopySign(1, transverse);
            if (!(anchor <= _sweep && Math.Abs(transverse) > AngularRoundoff &&
                Math.Abs(wall.Dot(_normal) - _offset) <= _tolerance / 8 &&
                wallNormal.Cross(_normal).Length * _minor <= _tolerance / 8 &&
                Math.Abs(local.OffsetFrom(default).Dot(_normal) - _offset) <= _tolerance / 8 &&
                capSense * wallNormal.Dot(_normal) < 0))
                throw new ArithmeticException("The torus wall rail does not have the required tangent contact at the cap.");

            var direction = reverseTube ? 1 : -1;
            if (!(wallRadius > Math.Max(0, direction * _minor * sinWall) * Math.Tan(_tube / 2)))
                throw new ArithmeticException("The cap branch does not advance monotonically across the round.");
            var start = anchor - SweepChange(_tube);
            if (!(start >= 0 && start < anchor))
                throw new ArithmeticException("The tangent cap leaves the retained part of the extended round.");

            var cuts = new SortedSet<double> { 0, _tube };
            var uDomain = _chart.ModeledDomain.U;
            var vDomain = _chart.ModeledDomain.V;
            for (var i = 1d; i < uDomain.Max; i++)
            {
                var angle = _chart.ToAnalyticParameters(new(i, vDomain.Min)).X;
                if (start < angle && angle < anchor)
                {
                    var low = 0d;
                    var high = _tube;
                    for (var step = 0; step < 52; step++)
                    {
                        var middle = low + (high - low) / 2;
                        if (anchor - SweepChange(middle) > angle)
                            low = middle;
                        else
                            high = middle;
                    }
                    cuts.Add(low + (high - low) / 2);
                }
            }
            for (var i = 1d; i < vDomain.Max; i++)
            {
                var angle = _chart.ToAnalyticParameters(new(uDomain.Min, i)).Y;
                cuts.Add(Math.Abs(angle - wallAngle));
            }
            var trace = new TorusSplineTrace();
            var previous = 0d;
            foreach (var cut in cuts.Skip(1))
            {
                var span = new ParameterInterval(previous, cut);
                FitTraceSpan(trace, span, fraction =>
                {
                    var angle = span.Evaluate(fraction);
                    var uv = _chart.ToSplineParameters(new(anchor - SweepChange(angle), ReadTube(angle)));
                    return _chart.ModeledDomain.Clamp(new(SnapTorusParameter(uv.X), SnapTorusParameter(uv.Y)));
                });
                previous = cut;
            }
            CommitTrace(trace);
            var result = _curves.Single();
            var trim = result.TorusParameters;
            var controls = trim.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
            {
                var uv = controls[i];
                var v = (uv.Y - vDomain.Min) / vDomain.Length;
                controls[i] = new((uv.X - uDomain.Min) / uDomain.Length, reverseTube ? 1 - v : v, 0);
            }
            // The trace runs away from the wall contact. Use the same sense as the
            // round rails, from the common face to the wall.
            var orientedTrim = new BSplineCurve(trim.Degree, controls, trim.Knots).Reverse();
            return new(result.Curve.Reverse(), orientedTrim, result.PlaneParameters.Reverse(),
                result.PlaneLiftDeviationBound, false) { TorusLiftDeviationBound = result.TorusLiftDeviationBound };

            double ReadTube(double angle) => reverseTube ? angle : _tube - angle;

            double SweepChange(double angle)
            {
                var radius = _major + _minor * Math.Cos(_phase + ReadTube(angle));
                var ratio = _minor / (Math.Abs(transverse) * radius);
                var sine = Math.Sqrt(ratio) * Math.Sin(angle / 2);
                // Factoring the gap into a half-angle avoids cancellation at the tangent rail.
                return 2 * Math.Asin(sine);
            }
        }
    }
}
