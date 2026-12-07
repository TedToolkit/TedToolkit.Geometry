// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts spring_curve in SolidCore's blend/blend_setback/spring.rs.

using static TedToolkit.Geometry.BernsteinPolynomial;

namespace TedToolkit.Geometry;

internal sealed record SetbackSpringHalf(HomogeneousBSplineCurve Curve, HomogeneousBSplineCurve TangentU, HomogeneousBSplineCurve TangentV,
    HomogeneousBSplineCurve2d? ParameterCurve);
internal sealed record SetbackSpring(SetbackFacePlane Plane, SetbackSpringHalf FromFirst, SetbackSpringHalf FromSecond);

internal static partial class SetbackCorner
{
    internal static SetbackSpring CreateSpring(SetbackFace face, Point3d p, Vector3d leavingP, Point3d q, Vector3d arrivingQ)
    {
        var plane = SetbackFacePlane.Create(face, p, q);
        var (start, dp) = plane.Project(p, leavingP);
        var (end, dq) = plane.Project(q, arrivingQ);
        var determinant = dp.X * dq.Y - dp.Y * dq.X;
        if (!(Math.Abs(determinant) > SetbackFacePlane.DirectionTolerance))
            throw new ArgumentException("The two rails run parallel in the setback parameter plane.");
        var (x, y) = (end.X - start.X, end.Y - start.Y);
        var a = (x * dq.Y - y * dq.X) / determinant;
        var b = (dp.X * y - dp.Y * x) / determinant;
        if (!(a > 0 && b > 0))
            throw new ArgumentException("The two rails cross behind their ends in the setback parameter plane.");
        double[] u = [start.X, start.X + a * dp.X, end.X];
        double[] v = [start.Y, start.Y + a * dp.Y, end.Y];

        var (nx, ny, nz, weights) = LiftSpring(plane, u, v);
        var origin = plane.Frame.Origin.OffsetFrom(default);
        var controls = new HomogeneousPoint3d[weights.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var w = weights[i];
            if (!(w > 0 && double.IsFinite(w)))
                throw new ArgumentException("The spring curve requires finite positive weights.");
            controls[i] = new(origin.Scale(w).Add(plane.Frame.ToWorld(new Vector3d(nx[i], ny[i], nz[i]))), w);
        }
        var (left, right) = SetbackFacePlane.Bezier(controls).Split(.5);
        var um = .25 * (u[0] + 2 * u[1] + u[2]);
        var vm = .25 * (v[0] + 2 * v[1] + v[2]);
        var first = plane.CreateTangentFields([u[0], .5 * (u[0] + u[1]), um], [v[0], .5 * (v[0] + v[1]), vm]);
        var second = plane.CreateTangentFields([u[2], .5 * (u[1] + u[2]), um], [v[2], .5 * (v[1] + v[2]), vm]);
        return new(plane, Half(left.ControlPoints, first), Half(right.Reverse().ControlPoints, second));

        SetbackSpringHalf Half(ReadOnlySpan<HomogeneousPoint3d> net,
            (HomogeneousBSplineCurve U, HomogeneousBSplineCurve V) fields)
        {
            plane.TryProjectBezier(net, out var parameters);
            return new(SetbackFacePlane.Bezier(net), fields.U, fields.V, parameters);
        }
    }

    internal static SetbackSpring[] ReadSprings(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackRound> rounds,
        ReadOnlySpan<SetbackCornerSide> cycle)
    {
        var springs = new SetbackSpring[cycle.Length];
        for (var i = 0; i < cycle.Length; i++)
        {
            var side = cycle[i];
            var previous = cycle[(i + cycle.Length - 1) % cycle.Length];
            var (p, tp) = ReadRail(side, rounds[side.RoundIndex].CornerAbove, start: true);
            var (q, tq) = ReadRail(previous, rounds[previous.RoundIndex].CornerAbove, start: false);
            springs[i] = CreateSpring(faces[side.FaceIndex], p, tp, q, tq.Scale(-1));
        }
        return springs;

        static (Point3d Point, Vector3d TowardCorner) ReadRail(SetbackCornerSide side, bool cornerAbove, bool start)
        {
            var t = start != side.Reversed ? 0d : 1d;
            var value = side.Section.Position.EvaluateHomogeneousJet(t).Point;
            var derivative = side.Section.First.EvaluateHomogeneousJet(t).Point;
            if (!value.TryGetCartesianPoint(out var point) ||
                !derivative.Numerator.Subtract(point.OffsetFrom(default).Scale(derivative.Weight)).TryNormalizeDirection(out var tangent))
                throw new ArithmeticException("A setback rail end has no finite tangent.");
            return (point, cornerAbove ? tangent : tangent.Scale(-1));
        }
    }

    private static (double[] X, double[] Y, double[] Z, double[] Weights) LiftSpring(SetbackFacePlane plane, double[] u, double[] v)
    {
        if (plane.Kind == SetbackFaceKind.Plane)
            return (u, v, [0, 0, 0], [1, 1, 1]);

        var uu = Multiply(u, u);
        var height = new double[5];
        var weights = new double[5];
        if (plane.Kind == SetbackFaceKind.Sphere)
        {
            var vv = Multiply(v, v);
            for (var i = 0; i < uu.Length; i++)
            {
                weights[i] = 1 + uu[i] + vv[i];
                height[i] = plane.Radius * (1 - uu[i] - vv[i]);
            }
            return (Scale(Elevate(u, 4), 2 * plane.Radius), Scale(Elevate(v, 4), 2 * plane.Radius), height, weights);
        }

        var radialX = new double[5];
        var radialY = Scale(Elevate(u, 4), 2);
        for (var i = 0; i < uu.Length; i++)
        {
            weights[i] = 1 + uu[i];
            radialX[i] = 1 - uu[i];
        }
        var hw = Multiply(v, weights);
        if (plane.Kind == SetbackFaceKind.Cone)
        {
            double[] radius = [plane.Radius + plane.Slope * v[0], plane.Radius + plane.Slope * v[1], plane.Radius + plane.Slope * v[2]];
            return (Multiply(radius, radialX), Multiply(radius, radialY), hw, Elevate(weights, 6));
        }

        // The cylinder's axial coordinate is quartic with the sextic's endpoint jets.
        height[0] = hw[0];
        height[1] = hw[0] + 1.5 * (hw[1] - hw[0]);
        height[3] = hw[6] - 1.5 * (hw[6] - hw[5]);
        height[2] = .5 * (height[1] + height[3]);
        height[4] = hw[6];
        return (Scale(radialX, plane.Radius), Scale(radialY, plane.Radius), height, weights);

        static double[] Scale(double[] controls, double multiplier)
        {
            for (var i = 0; i < controls.Length; i++)
                controls[i] *= multiplier;
            return controls;
        }
    }
}
