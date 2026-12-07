// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plane_section and conic_segment in SolidCore's blend/fillet_exact/rational.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryBuildExactRationalRound(ExactRoundContact firstContact, ExactRoundContact secondContact,
        RollingBallSpineSample start, RollingBallSpineSample middle, RollingBallSpineSample end, bool closed,
        double radius, double tolerance, bool allowNodal, [NotNullWhen(true)] out RationalRoundPatch? patch, bool extendNodal = false)
    {
        patch = null;
        if (!(radius > 0 && double.IsFinite(radius) && tolerance > 0 && double.IsFinite(tolerance)) || !middle.Center.IsFinite ||
            !(Math.Abs(Math.Abs(firstContact.CenterOffset) - radius) <= tolerance &&
              Math.Abs(Math.Abs(secondContact.CenterOffset) - radius) <= tolerance) ||
            !TryBuildRationalSpine(firstContact, secondContact, start, middle, end, closed, radius, tolerance,
                allowNodal, extendNodal, out var spine, out var canal, out var type))
            return false;
        return TryBuildCertifiedRationalRound(new(type, firstContact, secondContact, radius, middle.Center, tolerance,
            false, false, spine, new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.BSpline), canal, out patch);
    }

    private static bool TryBuildRationalSpine(ExactRoundContact firstContact, ExactRoundContact secondContact,
        RollingBallSpineSample start, RollingBallSpineSample middle, RollingBallSpineSample end, bool closed,
        double reach, double tolerance, bool allowNodal, bool extendNodal, [NotNullWhen(true)] out BSplineCurve? spine,
        out CanalGeometry canal, out ExactRoundClass type)
    {
        spine = null;
        canal = default;
        type = default;
        if (ReadRoundContact(firstContact) is not { } first || ReadRoundContact(secondContact) is not { } second ||
            !TryReadRevolvedSupport(first.Surface, out var a) || !TryReadRevolvedSupport(second.Surface, out var b) ||
            !TryOffsetQuadric(a, first.SignedOffset, tolerance, out var qa, out var ca) ||
            !TryOffsetQuadric(b, second.SignedOffset, tolerance, out var qb, out var cb))
            return false;
        var kind = ClassifyCanal(qa, qb, ca, cb, middle.Center, reach, tolerance, out var plane, out var node);
        if (kind is ExactRoundClass.Conic or ExactRoundClass.ConicPair)
        {
            if (!TryReadCanalSection(plane, qa.Kind == BlendSupportKind.Plane ? qb : qa, out var section) ||
                !TryBuildCanalSpine(section, start, middle, end, closed, tolerance, out spine))
                return false;
        }
        else if (!allowNodal || kind != ExactRoundClass.NodalQuartic || closed ||
            !TryBuildNodalCanalSpine(qa, qb, node, start.Center, middle.Center, end.Center, tolerance, extendNodal, out spine))
            return false;
        canal = new(spine.ToHomogeneousCurve(), qa, qb, ca, cb);
        type = kind.Value;
        return true;
    }

    private static bool TryReadCanalSection(Plane3d plane, CanalQuadric quadric, out CanalSection section)
    {
        section = default;
        var origin = quadric.Origin.Along(plane.Normal, plane.Origin.OffsetFrom(quadric.Origin).Dot(plane.Normal));
        var frame = Frame3d.FromPlane(plane.Normal, 0);
        var u = frame.XAxis;
        var v = frame.YAxis;
        var d = origin.OffsetFrom(quadric.Origin);
        var a11 = u.Dot(quadric.ApplyQuadratic(u));
        var a12 = u.Dot(quadric.ApplyQuadratic(v));
        var a22 = v.Dot(quadric.ApplyQuadratic(v));
        var halfDifference = .5 * (a11 - a22);
        var spread = double.Hypot(halfDifference, a12);
        var average = .5 * (a11 + a22);
        var high = average + spread;
        var low = average - spread;
        var (x, y) = halfDifference >= 0 ? (spread + halfDifference, a12) : (a12, spread - halfDifference);
        var norm = double.Hypot(x, y);
        var highAxis = norm > 0 ? u.Scale(x / norm).Add(v.Scale(y / norm)) : u;
        var lowAxis = plane.Normal.Cross(highAxis);
        var linear = quadric.ApplyQuadratic(d);
        var bh = linear.Dot(highAxis);
        var bl = linear.Dot(lowAxis);
        var constant = linear.Dot(d) - quadric.Radius * quadric.Radius;
        var scale = Math.Max(Math.Abs(high), Math.Abs(low));
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;

        var zero = 1e-12 * scale;
        if (Math.Abs(low) <= zero || Math.Abs(high) <= zero)
        {
            if (Math.Abs(high) <= zero)
                (high, bh, highAxis, bl, lowAxis) = (low, bl, lowAxis, bh, highAxis);
            if (!(Math.Abs(bl) > zero))
                return false;
            var vertex = origin.Along(highAxis, -bh / high).Along(lowAxis, -(constant - bh * bh / high) / (2 * bl));
            section = new(CanalSectionKind.Parabola, vertex, lowAxis.Scale(-high / (2 * bl)), highAxis);
        }
        else
        {
            var center = origin.Along(highAxis, -bh / high).Along(lowAxis, -bl / low);
            var level = bh * (bh / high) + bl * (bl / low) - constant;
            var alongHigh = level / high;
            var alongLow = level / low;
            if (alongHigh > 0 && alongLow > 0)
                section = new(CanalSectionKind.Ellipse, center, highAxis.Scale(Math.Sqrt(alongHigh)), lowAxis.Scale(Math.Sqrt(alongLow)));
            else if (alongHigh > 0 && alongLow < 0)
                section = new(CanalSectionKind.Hyperbola, center, highAxis.Scale(Math.Sqrt(alongHigh)), lowAxis.Scale(Math.Sqrt(-alongLow)));
            else if (alongLow > 0 && alongHigh < 0)
                section = new(CanalSectionKind.Hyperbola, center, lowAxis.Scale(Math.Sqrt(alongLow)), highAxis.Scale(Math.Sqrt(-alongHigh)));
            else
                return false;
        }
        return section.Origin.IsFinite && section.First.IsFinite && section.Second.IsFinite &&
            section.First.Length > 0 && section.Second.Length > 0;
    }

    private static bool TryBuildCanalSpine(CanalSection section, RollingBallSpineSample start, RollingBallSpineSample middle,
        RollingBallSpineSample end, bool closed, double tolerance, [NotNullWhen(true)] out BSplineCurve? spine)
    {
        spine = null;
        var branch = section.Kind == CanalSectionKind.Hyperbola && start.Center.OffsetFrom(section.Origin).Dot(section.First) < 0 ? -1 : 1;
        var t0 = section.ParameterOf(start.Center, branch);
        var tm = section.ParameterOf(middle.Center, branch);
        var t1 = section.ParameterOf(end.Center, branch);
        if (!(section.Evaluate(t0, branch).OffsetFrom(start.Center).Length <= tolerance &&
              section.Evaluate(tm, branch).OffsetFrom(middle.Center).Length <= tolerance &&
              section.Evaluate(t1, branch).OffsetFrom(end.Center).Length <= tolerance))
            return false;
        var span = t1 - t0;
        if (section.Kind == CanalSectionKind.Ellipse)
        {
            span = Wrap(span);
            var tangent = section.Second.Scale(Math.Cos(t0)).Subtract(section.First.Scale(Math.Sin(t0)));
            if (closed)
                span = Math.CopySign(Math.Tau, tangent.Dot(start.Derivative));
            else if (Wrap(tm - t0) > span)
                span -= Math.Tau;
        }
        else if (closed || tm < Math.Min(t0, t1) || tm > Math.Max(t0, t1))
            return false;
        var maximum = section.Kind == CanalSectionKind.Ellipse ? Math.PI / 2 : .5;
        var needed = section.Kind == CanalSectionKind.Parabola ? 4 : Math.Ceiling(Math.Abs(span) / maximum);
        if (!(Math.Abs(span) > 0 && needed <= 256))
            return false;
        var count = Math.Max(2, (int)needed);
        var controls = new Point3d[count * 2 + 1];
        var weights = new double[controls.Length];
        var knots = new double[controls.Length + 3];
        controls[0] = section.Evaluate(t0, branch);
        weights[0] = 1;
        for (var i = 0; i < count; i++)
        {
            var from = t0 + span * i / count;
            var to = t0 + span * (i + 1) / count;
            var half = (to - from) * .5;
            var weight = section.Kind switch
            {
                CanalSectionKind.Ellipse => Math.Cos(half),
                CanalSectionKind.Hyperbola => Math.Cosh(half),
                _ => 1,
            };
            var next = i * 2 + 2;
            controls[next - 1] = section.Kind == CanalSectionKind.Parabola
                ? controls[next - 2].Along(section.Second.Add(section.First.Scale(2 * from)), half)
                : section.Origin.Along(section.Evaluate(from + half, branch).OffsetFrom(section.Origin), 1 / weight);
            controls[next] = closed && i == count - 1 ? controls[0] : section.Evaluate(to, branch);
            weights[next - 1] = weight;
            weights[next] = 1;
            var length = Math.Max(tolerance, controls[next].OffsetFrom(controls[next - 2]).Length);
            knots[next + 1] = knots[next + 2] = knots[next] + length;
        }
        knots[^1] = knots[^2];
        spine = new(2, controls, knots, weights);
        return true;

        static double Wrap(double value) => value - Math.Tau * Math.Floor(value / Math.Tau);
    }

    private enum CanalSectionKind { Ellipse, Hyperbola, Parabola }

    private readonly record struct CanalSection(CanalSectionKind Kind, Point3d Origin, Vector3d First, Vector3d Second)
    {
        internal Point3d Evaluate(double t, int branch) => Kind switch
        {
            CanalSectionKind.Ellipse => Origin.Along(First, Math.Cos(t)).Along(Second, Math.Sin(t)),
            CanalSectionKind.Hyperbola => Origin.Along(First, branch * Math.Cosh(t)).Along(Second, branch * Math.Sinh(t)),
            _ => Origin.Along(First, t * t).Along(Second, t),
        };

        internal double ParameterOf(Point3d point, int branch)
        {
            var relative = point.OffsetFrom(Origin);
            var x = relative.Dot(First) / First.LengthSquared;
            var y = relative.Dot(Second) / Second.LengthSquared;
            return Kind switch
            {
                CanalSectionKind.Ellipse => Math.Atan2(y, x),
                CanalSectionKind.Hyperbola => Math.Asinh(branch * y),
                _ => y,
            };
        }
    }
}
