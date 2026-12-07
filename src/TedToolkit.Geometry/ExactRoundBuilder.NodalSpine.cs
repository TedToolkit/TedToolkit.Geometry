// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nodal_quartic and NodalArc in SolidCore's blend/fillet_exact/rational.rs.

using System.Diagnostics.CodeAnalysis;
using Field = TedToolkit.Geometry.BernsteinSurfaceVector;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryBuildNodalCanalSpine(CanalQuadric first, CanalQuadric second, Point3d node,
        Point3d start, Point3d middle, Point3d end, double tolerance, bool extend, [NotNullWhen(true)] out BSplineCurve? spine)
    {
        spine = null;
        var from = start.OffsetFrom(node);
        var to = end.OffsetFrom(node);
        var fromNode = from.Length <= tolerance;
        var toNode = to.Length <= tolerance;
        if (fromNode && toNode)
            return false;
        var g1 = first.ApplyQuadratic(node.OffsetFrom(first.Origin));
        var g2 = second.ApplyQuadratic(node.OffsetFrom(second.Origin));
        if (!g1.TryNormalizeDirection(out var normal))
            return false;
        var cone = new NodalCone(first, second, g2.Dot(normal) / g1.Length);
        if (!TryReadNodalRays(cone, normal, out var firstRay, out var secondRay))
            return false;

        var lastBranch = fromNode || toNode ? 1 : 0;
        for (var branch = 0; branch <= lastBranch; branch++)
        {
            var tip = branch == 0 ? firstRay : secondRay;
            var axis = lastBranch == 0 || branch == 1 ? firstRay : secondRay;
            for (var sign = 1; sign >= -1; sign -= 2)
            {
                var arc = new NodalArc(cone, node, g1, axis, (fromNode ? tip : from).Scale(sign), toNode ? tip : to);
                if (arc.FollowsContacts(start, middle, end, tolerance) &&
                    TryWriteNodalSpine(arc, extend ? arc.ExtendedInterval() : new(0, 1), tolerance, out spine))
                    return true;
            }
        }
        return false;
    }

    private static bool TryReadNodalRays(NodalCone cone, Vector3d normal, out Vector3d first, out Vector3d second)
    {
        first = second = default;
        var frame = Frame3d.FromPlane(normal, 0);
        var u = frame.XAxis;
        var v = frame.YAxis;
        var cu = cone.Apply(u);
        var cv = cone.Apply(v);
        var c11 = u.Dot(cu);
        var c12 = u.Dot(cv);
        var c22 = v.Dot(cv);
        var discriminant = Math.FusedMultiplyAdd(c12, c12, -c11 * c22);
        if (!(discriminant > 0) || c11 == 0 && c22 == 0)
            return false;
        var root = Math.Sqrt(discriminant);
        return Read(root).TryNormalizeDirection(out first) && Read(-root).TryNormalizeDirection(out second);

        Vector3d Read(double signedRoot) => Math.Abs(c22) >= Math.Abs(c11)
            ? u.Scale(c22).Add(v.Scale(-c12 + signedRoot))
            : u.Scale(-c12 - signedRoot).Add(v.Scale(c11));
    }

    private static bool TryWriteNodalSpine(NodalArc arc, ParameterInterval interval, double tolerance,
        [NotNullWhen(true)] out BSplineCurve? spine)
    {
        const int count = 16;
        const int degree = 4;
        spine = null;
        var points = new Point3d[count * degree + 1];
        var weights = new double[points.Length];
        var knots = new double[points.Length + degree + 1];
        for (var piece = 0; piece < count; piece++)
        {
            var a = arc.Direction(interval.Evaluate((double)piece / count));
            var b = arc.Direction(interval.Evaluate((piece + 1d) / count));
            var aa = arc.Polar(a, a);
            var ab = arc.Polar(a, b);
            var bb = arc.Polar(b, b);
            var v = PolynomialField(aa, ab, bb);
            var av = PolynomialField(arc.Cone.First.ApplyQuadratic(aa), arc.Cone.First.ApplyQuadratic(ab),
                arc.Cone.First.ApplyQuadratic(bb));
            var w = v.Dot(av).Coefficients;
            var displacement = v.Multiply(v.Dot(Constant(arc.Gradient)).Scale(-2));
            var x = displacement.X.Coefficients;
            var y = displacement.Y.Coefficients;
            var z = displacement.Z.Coefficients;
            var firstWeight = w[0];
            var lastWeight = w[^1];
            // Equal endpoint weights keep the adjoining pieces in one common projective scale.
            var increment = Math.Sqrt(Math.Sqrt(firstWeight / lastWeight));
            if (!(increment > 0 && double.IsFinite(increment)))
                return false;
            var multiplier = 1 / firstWeight;
            var at = piece * degree;
            for (var i = 0; i <= degree; i++)
            {
                var weight = i is 0 or degree ? 1d : w[i] * multiplier;
                var point = arc.Node.Along(new(x[i], y[i], z[i]), 1 / w[i]);
                if (!point.IsFinite || !(weight > 0 && double.IsFinite(weight)))
                    return false;
                if (piece != 0 && i == 0)
                {
                    if (point.OffsetFrom(points[at]).Length > tolerance)
                        return false;
                }
                else
                {
                    points[at + i] = point;
                    weights[at + i] = weight;
                }
                multiplier *= increment;
            }
            var span = Math.Max(tolerance, points[at + degree].OffsetFrom(points[at]).Length);
            var previous = knots[at + degree];
            if (!(previous + span > previous))
                return false;
            knots.AsSpan(at + degree + 1, degree).Fill(previous + span);
        }
        knots[^1] = knots[^2];
        spine = new(degree, points, knots, weights);
        return true;

        static Field PolynomialField(Vector3d a, Vector3d b, Vector3d c) =>
            new(new(2, 0, [a.X, b.X, c.X]), new(2, 0, [a.Y, b.Y, c.Y]), new(2, 0, [a.Z, b.Z, c.Z]));
    }

    private readonly record struct NodalCone(CanalQuadric First, CanalQuadric Second, double Ratio)
    {
        internal Vector3d Apply(Vector3d value) => Second.ApplyQuadratic(value).Subtract(First.ApplyQuadratic(value).Scale(Ratio));
    }

    private readonly record struct NodalArc(NodalCone Cone, Point3d Node, Vector3d Gradient, Vector3d Ray,
        Vector3d From, Vector3d To)
    {
        internal Vector3d Direction(double parameter) => From.Scale(1 - parameter).Add(To.Scale(parameter));

        internal Vector3d Polar(Vector3d a, Vector3d b)
        {
            var ca = Cone.Apply(a);
            var cb = Cone.Apply(b);
            return Ray.Scale(a.Dot(cb)).Subtract(b.Scale(Ray.Dot(ca))).Subtract(a.Scale(Ray.Dot(cb)));
        }

        internal bool FollowsContacts(Point3d start, Point3d middle, Point3d end, double tolerance)
        {
            var plane = Ray.Cross(middle.OffsetFrom(Node));
            var before = plane.Dot(From);
            var after = plane.Dot(To);
            var at = before / (before - after);
            if (!(at > 0 && at < 1) || !Matches(0, start, tolerance) || !Matches(at, middle, tolerance) || !Matches(1, end, tolerance))
                return false;
            var (_, g, w) = Read(.5);
            var (_, _, w0) = Read(0);
            var (_, _, w1) = Read(1);
            if (!(w0 * w > 0 && w1 * w > 0))
                return false;
            for (var i = 1; i < 64; i++)
            {
                var (_, gradient, weight) = Read(i / 64d);
                if (!(gradient * g > 0 && weight * w > 0))
                    return false;
            }
            return true;
        }

        internal ParameterInterval ExtendedInterval()
        {
            // SolidCore leaves a step of clearance from the node and the projective pole.
            const double step = .5 / 32;
            var (_, gradient, weight) = Read(.5);
            var arc = this;
            return new(Extend(0, -1), Extend(1, 1));

            double Extend(double endpoint, int sign)
            {
                var reached = 0;
                while (reached < 32 && Clear(endpoint + sign * (reached + 2) * step))
                    reached++;
                if (reached > 0)
                    return endpoint + sign * reached * step;

                // A branch can reach its node inside the first proposed step. Find the usable
                // part of that step so a nearby end face can still intersect the extended form.
                var low = 0d;
                var high = 2 * step;
                for (var i = 0; i < 32; i++)
                {
                    var distance = double.Lerp(low, high, .5);
                    if (Clear(endpoint + sign * distance))
                        low = distance;
                    else
                        high = distance;
                }
                return endpoint + sign * .75 * low;
            }

            bool Clear(double parameter)
            {
                var (_, g, w) = arc.Read(parameter);
                return g * gradient > 0 && w * weight > 0;
            }
        }

        private bool Matches(double parameter, Point3d point, double tolerance)
        {
            var (v, g, w) = Read(parameter);
            return Node.Along(v, -2 * g / w).OffsetFrom(point).Length <= tolerance;
        }

        private (Vector3d Direction, double Gradient, double Weight) Read(double parameter)
        {
            var direction = Direction(parameter);
            var v = Polar(direction, direction);
            return (v, Gradient.Dot(v), v.Dot(Cone.First.ApplyQuadratic(v)));
        }
    }
}
