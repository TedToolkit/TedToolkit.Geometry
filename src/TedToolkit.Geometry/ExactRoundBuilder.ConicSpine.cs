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

    private static bool TryReadCanalSection(Plane3d plane, CanalQuadric quadric, out CanalSection section) =>
        TryReadCanalSection(plane, quadric, out section, out _);

    private static bool TryReadCanalSection(Plane3d plane, CanalQuadric quadric, out CanalSection section,
        out RoundSectionFailure? failure)
    {
        section = default;
        failure = null;
        if (!plane.Origin.IsFinite || !plane.Normal.TryUnitize(out var normal))
            return false;
        var axis = quadric.Kind == BlendSupportKind.Sphere ? normal : quadric.Axis;
        if (!axis.TryUnitize(out axis))
            return false;
        var radial = 1d;
        var axial = quadric.Kind == BlendSupportKind.Cylinder ? 0d : 1d;
        if (quadric.Kind == BlendSupportKind.Cone)
        {
            var (sin, cos) = Math.SinCos(quadric.Angle);
            radial = cos * cos;
            axial = -sin * sin;
        }
        var radiusSquared = quadric.Radius * quadric.Radius;
        var inPlane = axis.Subtract(normal.Scale(axis.Dot(normal)));
        var u = inPlane.TryGetLengthAndDirection(out var length, out var direction) && length > Line3d.EffectiveZero
            ? normal.Cross(direction) : normal.Cross(LeastAlignedAxis(normal));
        if (!u.TryUnitize(out u) || !normal.Cross(u).TryUnitize(out var v))
            return false;
        var s = axis.Dot(v);
        var t = axis.Dot(normal);
        var alongV = radial * t * t + axial * s * s;
        var coupling = (axial - radial) * s * t;
        var scale = Math.Max(radial, Math.Abs(alongV));
        var zero = Line3d.EffectiveZero * scale;
        if (!(radial > zero))
        {
            failure = new(RoundSectionRefusal.NoQuadraticForm, scale);
            return false;
        }
        var delta = quadric.Origin.OffsetFrom(plane.Origin);
        var pn = delta.Dot(normal);
        // Project the quadric origin onto the plane. This retains coordinates when the supplied
        // plane origin is translated far along either principal direction.
        var projected = quadric.Origin.Along(normal, -pn);
        if (Math.Abs(alongV) <= zero)
        {
            var linear = coupling * pn;
            var constant = (radial * s * s + axial * t * t) * pn * pn - radiusSquared;
            if (Math.Abs(linear) <= zero * Math.Max(Math.Abs(pn), quadric.Radius))
            {
                var discriminant = -4 * radial * constant;
                if (double.IsFinite(discriminant))
                    failure = new(discriminant < 0 ? RoundSectionRefusal.Empty : RoundSectionRefusal.Lines,
                        scale, Discriminant: discriminant);
                return false;
            }
            var vertex = projected.Along(v, constant / (2 * linear));
            section = new(CanalSectionKind.Parabola, vertex, v.Scale(radial / (2 * linear)), u);
        }
        else
        {
            // The Schur complement avoids subtracting two large squared distances to a shallow cone's apex.
            var centered = radial * axial * pn * pn / alongV - radiusSquared;
            var d0 = -centered / radial;
            var d1 = -centered / alongV;
            var center = projected.Along(v, coupling * pn / alongV);
            if (d0 > 0 && d1 > 0)
                section = new(CanalSectionKind.Ellipse, center, u.Scale(Math.Sqrt(d0)), v.Scale(Math.Sqrt(d1)));
            else if (d0 > 0 && d1 < 0)
                section = new(CanalSectionKind.Hyperbola, center, u.Scale(Math.Sqrt(d0)), v.Scale(Math.Sqrt(-d1)));
            else if (d1 > 0 && d0 < 0)
                section = new(CanalSectionKind.Hyperbola, center, v.Scale(Math.Sqrt(d1)), u.Scale(Math.Sqrt(-d0)));
            else
            {
                if (double.IsFinite(centered))
                {
                    var reason = centered != 0 ? RoundSectionRefusal.Empty :
                        alongV > 0 ? RoundSectionRefusal.Point : RoundSectionRefusal.Lines;
                    failure = new(reason, scale, CenteredValue: centered);
                }
                return false;
            }
        }
        var a = section.First.Length;
        var b = section.Second.Length;
        return section.Origin.IsFinite && a > 0 && double.IsFinite(a) && b > 0 && double.IsFinite(b);

        static Vector3d LeastAlignedAxis(Vector3d n)
        {
            if (Math.Abs(n.X) <= Math.Abs(n.Y) && Math.Abs(n.X) <= Math.Abs(n.Z))
                return new(1, 0, 0);
            return Math.Abs(n.Y) <= Math.Abs(n.Z) ? new(0, 1, 0) : new(0, 0, 1);
        }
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
