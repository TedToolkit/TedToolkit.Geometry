// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's boolean/topology_intersector/coincident_strip.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private const double StripMinimumSine = 1e-6;
    private const double StripUnitRoundoff = 1d / (1L << 53);

    internal static bool IsCrossingInsidePlanarStrip((Brep Body, BrepFaceId Face) first, PlanarSurface3d firstPlane,
        (Brep Body, BrepFaceId Face) second, PlanarSurface3d secondPlane, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!ReadStripPlane(firstPlane, out var a) || !ReadStripPlane(secondPlane, out var b))
            return false;
        if (a.Normal.Dot(b.Normal) < 0)
            b = b with { Normal = b.Normal.Scale(-1) };
        var sine = a.Normal.Cross(b.Normal).Length;
        if (!(sine > StripMinimumSine))
            return false;
        sine = Math.Min(1, sine + Gamma(12));

        var edgesA = first.Body.GetFaceEdgeIds(first.Face);
        var edgesB = second.Body.GetFaceEdgeIds(second.Face);
        if (!Crosses(first.Body, edgesA, a, b) || !Crosses(second.Body, edgesB, b, a))
            return false;
        var tolerance = first.Body.Tolerance + second.Body.Tolerance;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        var left = WithinBand(first.Body, edgesA, a, b, 1);
        var right = WithinBand(second.Body, edgesB, b, a, -1);
        return (left.Above || right.Above) && (left.Below || right.Below);

        bool Crosses(Brep body, ReadOnlySpan<BrepEdgeId> edges, StripPlane own, StripPlane other)
        {
            var above = false;
            var below = false;
            foreach (var id in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = body.GetEdge(id);
                for (var i = 0; i < 2; i++)
                {
                    var t = i == 0 ? edge.Interval.Min : edge.Interval.Max;
                    var side = i == 0 ? SplineKnotSide.Right : SplineKnotSide.Left;
                    Point3d point;
                    try
                    {
                        point = edge.Curve.Evaluate(t, side);
                    }
                    catch (ArithmeticException)
                    {
                        return false;
                    }
                    if (!point.IsFinite)
                        return false;
                    var error = Gamma(8) * point.OffsetFrom(default).Length;
                    var margin = BoundarySlack(own, new(point), sine, edge.Tolerance, error);
                    var distance = other.Distance(new(point));
                    above |= distance.Low > margin;
                    below |= distance.High < -margin;
                }
                if (above && below)
                    return true;
            }
            return false;
        }

        (bool Above, bool Below) WithinBand(Brep body, ReadOnlySpan<BrepEdgeId> edges, StripPlane own, StripPlane other, int sense)
        {
            var above = !edges.IsEmpty;
            var below = above;
            foreach (var id in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = body.GetEdge(id);
                var hull = ReadStripHull(edge.Curve, edge.Interval);
                if (hull.Length == 0)
                    return default;
                foreach (var point in hull)
                {
                    var margin = BoundarySlack(own, point, sine, edge.Tolerance, 0);
                    var distance = other.Distance(point);
                    above &= ((Interval)(sense > 0 ? distance.High : -distance.Low) + margin).High < tolerance;
                    below &= ((Interval)(sense > 0 ? -distance.Low : distance.High) + margin).High < tolerance;
                }
                if (!above && !below)
                    break;
            }
            return (above, below);
        }
    }

    private static double BoundarySlack(StripPlane own, RoundedVector3d point, double sine, double edgeTolerance, double pointError) =>
        (((Interval)own.Distance(point).Magnitude + pointError) + (Interval)sine * ((Interval)edgeTolerance + pointError)).High;

    private static RoundedVector3d[] ReadStripHull(ICurve3d curve, ParameterInterval interval)
    {
        if (curve is LineSegment3d segment)
        {
            var start = new RoundedVector3d(segment.Start);
            var axis = new RoundedVector3d(segment.End) - start;
            return [start + axis * interval.Min, start + axis * interval.Max];
        }
        if (curve is Line3d line)
        {
            var origin = new RoundedVector3d(line.Origin);
            var axis = new RoundedVector3d(line.Direction);
            return [origin + axis * interval.Min, origin + axis * interval.Max];
        }
        if (curve is not BSplineCurve spline || !CertifiedSplinePieceBounds.CanClip(spline.Knots, spline.Degree, interval))
            return [];
        try
        {
            var controls = CertifiedSplinePieceBounds.ReadControls(spline.ControlPoints, spline.Weights, out var scale);
            var clipped = CertifiedSplinePieceBounds.Clip(controls, spline.Knots, spline.Degree, 1, interval);
            var hull = new RoundedVector3d[clipped.Length];
            for (var i = 0; i < hull.Length; i++)
            {
                var c = clipped[i];
                if (!(c.Weight.Low > 0))
                    return [];
                var point = new RoundedVector3d(c.X.TightDivide(c.Weight).TightMultiply(scale),
                    c.Y.TightDivide(c.Weight).TightMultiply(scale), c.Z.TightDivide(c.Weight).TightMultiply(scale));
                if (!point.IsFinite)
                    return [];
                hull[i] = point;
            }
            return hull;
        }
        catch (ArithmeticException)
        {
            return [];
        }
    }

    private static bool ReadStripPlane(PlanarSurface3d surface, out StripPlane plane)
    {
        plane = default;
        if (!surface.AxisU.TryNormalizeDirection(out var u) || !surface.AxisV.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out var normal))
            return false;
        plane = new(surface.Origin, normal);
        return true;
    }

    private static double Gamma(int count) => count * StripUnitRoundoff / (1 - count * StripUnitRoundoff);

    private readonly record struct StripPlane(Point3d Origin, Vector3d Normal)
    {
        internal Interval Distance(RoundedVector3d point)
        {
            var rounding = Gamma(16) * (point.ScaledLength().High + Origin.OffsetFrom(default).Length);
            var distance = (point - new RoundedVector3d(Origin)).Dot(new(Normal));
            return distance + new Interval(-rounding, rounding);
        }
    }
}
