// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/curve/curve/turning.rs::Curve::directional_ends and p9.rs::add_perpendicular_points.

namespace TedToolkit.Geometry;

internal static partial class CurveDirectionalEnds
{
    internal static Vector3d Normalize(Vector3d direction)
    {
        if (!direction.IsFinite || direction == default)
            throw new ArgumentException("The direction must be finite and nonzero.", nameof(direction));
        var scaled = direction.Divide(direction.MaximumMagnitude);
        return scaled.Divide(Math.Sqrt(scaled.LengthSquared));
    }

    internal static (Point3d Minimum, Point3d Maximum) Get(ICurve3d curve, ParameterInterval interval,
        Vector3d direction, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var axis = Normalize(direction);
        if (!(double.IsFinite(interval.Min) && double.IsFinite(interval.Max) && interval.Min <= interval.Max))
            throw new ArgumentException("The trimmed curve interval must be finite and ordered.", nameof(interval));

        var first = Evaluate(curve, interval.Min);
        var minimum = first;
        var maximum = first;
        Include(Evaluate(curve, interval.Max));
        if (interval.Min == interval.Max)
            return (minimum, maximum);

        switch (curve)
        {
            case Line3d or LineSegment3d:
                break;
            case Polyline3d polyline:
                for (var t = 1; t < polyline.Points.Length - 1; t++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (t > interval.Min && t < interval.Max)
                        Include(Evaluate(curve, t));
                }
                break;
            case Circle3d circle:
                IncludeConic(circle.Frame, circle.Radius, circle.Radius, interval, circle.Evaluate);
                break;
            case CircularArc3d arc:
                IncludeConic(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, interval, arc.Circle.Evaluate);
                break;
            case Ellipse3d ellipse:
                IncludeConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, interval, ellipse.Evaluate);
                break;
            case EllipticalArc3d ellipticalArc:
                var angles = new ParameterInterval(ellipticalArc.StartAngleRadians + ellipticalArc.SweepRadians * interval.Min,
                    ellipticalArc.StartAngleRadians + ellipticalArc.SweepRadians * interval.Max);
                IncludeConic(ellipticalArc.Ellipse.Frame, ellipticalArc.Ellipse.XRadius, ellipticalArc.Ellipse.YRadius, angles, ellipticalArc.Ellipse.Evaluate,
                    ellipticalArc.SweepRadians < 0);
                break;
            case BSplineCurve spline:
                AddSplineEnds(spline, interval, first, axis, Include, cancellationToken);
                break;
            case HomogeneousBSplineCurve homogeneous:
                AddSplineEnds(homogeneous, interval, first, axis, Include, cancellationToken);
                break;
            case HermiteCurve3d hermite:
                AddHermiteEnds(hermite, interval, axis, Include, cancellationToken);
                break;
            case SurfaceIsoCurve3d iso:
                var isoEnds = Get(iso.ToBSplineCurve(), interval, axis, cancellationToken);
                Include(isoEnds.Minimum);
                Include(isoEnds.Maximum);
                break;
            case CurveOnSurface trace when trace.TryExtractExactIsoparametricCurve(interval, out var exact):
                var traceEnds = Get(exact, interval, axis, cancellationToken);
                Include(traceEnds.Minimum);
                Include(traceEnds.Maximum);
                break;
            default:
                throw new NotSupportedException("This curve has no exact directional extrema evaluator.");
        }
        return (minimum, maximum);

        void Include(Point3d point)
        {
            if (!point.IsFinite)
                throw new ArithmeticException("A directional extremum has a nonfinite position.");
            if (axis.Dot(point.OffsetFrom(minimum)) < 0)
                minimum = point;
            if (axis.Dot(point.OffsetFrom(maximum)) > 0)
                maximum = point;
        }

        void IncludeConic(Frame3d frame, double radiusX, double radiusY, ParameterInterval angles,
            Func<double, Point3d> evaluate, bool reversed = false)
        {
            // A conic's orthogonal-tangent sites are its two projected sinusoid turning angles.
            var x = frame.XAxis.Dot(axis) * radiusX;
            var y = frame.YAxis.Dot(axis) * radiusY;
            if (!(double.IsFinite(x) && double.IsFinite(y)))
                throw new ArithmeticException("The conic's projected radii are nonfinite.");
            if (x == 0 && y == 0)
                return;
            var phase = Math.Atan2(y, x);
            List<double> stations = [];
            Add(phase);
            Add(phase + Math.PI);
            stations.Sort();
            if (reversed)
                stations.Reverse();
            foreach (var t in stations)
                Include(evaluate(t));

            void Add(double angle)
            {
                var firstAngle = angle + Math.Ceiling((angles.Min - angle) / Math.Tau) * Math.Tau;
                if (angles.Contains(firstAngle))
                    stations.Add(firstAngle);
            }
        }
    }

    private static Point3d Evaluate(ICurve3d curve, double parameter)
    {
        var point = curve switch
        {
            Circle3d circle => circle.Evaluate(parameter),
            CircularArc3d arc => arc.Circle.Evaluate(parameter),
            Ellipse3d ellipse => ellipse.Evaluate(parameter),
            BSplineCurve spline => spline.Evaluate(parameter, SplineKnotSide.Left),
            HomogeneousBSplineCurve homogeneous => homogeneous.Evaluate(parameter, SplineKnotSide.Left),
            _ => curve.Evaluate(parameter, SplineKnotSide.Left),
        };
        return point.IsFinite ? point : throw new ArithmeticException("A curve point is nonfinite.");
    }
}
