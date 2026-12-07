// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/implicit.rs::{spine_on_offsets,lies_on_canal}.

using Polynomial = TedToolkit.Geometry.BernsteinSurfacePolynomial;

namespace TedToolkit.Geometry;

internal static class ExactCanalCertificate
{
    private const double UnitRoundoff = 1.1102230246251565e-16;

    internal static bool LiesOnOffsets(HomogeneousBSplineCurve spine, CanalQuadric first, CanalQuadric second)
    {
        var anchor = spine.ControlPoints[0];
        var origin = anchor.Numerator.Divide(anchor.Weight).AsPoint();
        if (!origin.IsFinite)
            return false;
        var knots = SpanEnds(spine);
        for (var i = 1; i < knots.Length; i++)
        {
            var piece = spine.Extract(new(knots[i - 1], knots[i]));
            var controls = ReadCurve(piece, origin, alongV: false);
            if (!LiesOnOffset(controls, piece.Degree, origin, first) || !LiesOnOffset(controls, piece.Degree, origin, second))
                return false;
        }
        return true;
    }

    private static bool LiesOnOffset(Controls controls, int degree, Point3d origin, CanalQuadric quadric)
    {
        var projection = Dot(controls, quadric.Axis);
        Polynomial residual;
        double scale;
        var shift = origin.OffsetFrom(quadric.Origin);
        var worldOrigin = quadric.Origin.OffsetFrom(default);
        var weight = controls.Weight.MaximumAbsoluteCoefficient;
        var size = controls.MaximumCoordinate + origin.MaximumMagnitude * weight;
        var ww = controls.Weight.Multiply(controls.Weight);
        if (quadric.Kind == BlendSupportKind.Plane)
        {
            residual = projection.Multiply(controls.Weight).AddScaled(ww, shift.Dot(quadric.Axis));
            scale = quadric.Axis.MaximumMagnitude * size * weight + Math.Abs(worldOrigin.Dot(quadric.Axis)) * weight * weight;
        }
        else
        {
            var identity = quadric.Kind == BlendSupportKind.Cone ? Math.Pow(Math.Cos(quadric.Angle), 2) : 1d;
            var axial = quadric.Kind == BlendSupportKind.Sphere ? default : quadric.Axis;
            var radiusSquared = quadric.Radius * quadric.Radius;
            var linear = shift.Scale(identity).Subtract(axial.Scale(axial.Dot(shift)));
            var constant = shift.Dot(linear) - radiusSquared;
            residual = SquaredNorm(controls).Scale(identity)
                .AddScaled(projection.Multiply(projection), -1)
                .AddScaled(Dot(controls, linear).Multiply(controls.Weight), 2)
                .AddScaled(ww, constant);

            var matrix = Math.Max(Math.Max(Math.Abs(identity - axial.X * axial.X), Math.Abs(identity - axial.Y * axial.Y)),
                Math.Abs(identity - axial.Z * axial.Z));
            matrix = Math.Max(matrix, Math.Max(Math.Max(Math.Abs(axial.X * axial.Y), Math.Abs(axial.X * axial.Z)), Math.Abs(axial.Y * axial.Z)));
            var worldLinear = worldOrigin.Scale(identity).Subtract(axial.Scale(axial.Dot(worldOrigin)));
            var worldConstant = worldOrigin.Dot(worldLinear) - radiusSquared;
            scale = matrix * size * size + 2 * worldLinear.MaximumMagnitude * size * weight + Math.Abs(worldConstant) * weight * weight;
        }
        return WithinRoundoff(residual, scale, 8 * (degree + 1) + 16);
    }

    internal static bool LiesOnCanal(BSplineSurface surface, HomogeneousBSplineCurve spine, ExactRoundLeaderMap map, double radius)
    {
        if (!double.IsFinite(map.Offset) || !double.IsFinite(map.Scale) || map.Scale == 0 ||
            map.Axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            return false;
        var first = spine.ControlPoints[0];
        var origin = first.Numerator.Divide(first.Weight).AsPoint();
        if (!origin.IsFinite)
            return false;

        var alongV = map.Axis == SurfaceParameterAxis.V;
        var patches = surface.DecomposeToBezierPatches();
        var alongCount = patches.GetLength(alongV ? 1 : 0);
        var acrossCount = patches.GetLength(alongV ? 0 : 1);
        var knots = SpanEnds(spine);
        for (var i = 0; i < alongCount; i++)
        {
            var startingPatch = alongV ? patches[0, i] : patches[i, 0];
            var span = alongV ? startingPatch.ActiveSurfaceBounds.V : startingPatch.ActiveSurfaceBounds.U;
            if (!TryLocateSpan(map, span, knots, out var start, out var end))
                return false;
            var curve = spine.Extract(new(start, end));
            var leader = ReadCurve(start <= end ? curve : curve.Reverse(), origin, alongV);
            for (var j = 0; j < acrossCount; j++)
            {
                var patch = alongV ? patches[j, i] : patches[i, j];
                if (!LiesOnCanalPatch(patch, leader, origin, radius, curve.Degree))
                    return false;
            }
        }
        return true;
    }

    private static bool TryLocateSpan(ExactRoundLeaderMap map, ParameterInterval span, double[] knots, out double start, out double end)
    {
        var a = map.Offset + map.Scale * span.Min;
        var b = map.Offset + map.Scale * span.Max;
        var middle = a + (b - a) * .5;
        var index = Array.BinarySearch(knots, middle);
        if (index < 0)
            index = ~index - 1;
        start = end = 0;
        if (index < 0 || index >= knots.Length - 1)
            return false;
        var (lo, hi) = (knots[index], knots[index + 1]);
        if (!Clamp(a, span.Min, lo, hi, out start) || !Clamp(b, span.Max, lo, hi, out end))
            return false;
        return start != end;

        bool Clamp(double parameter, double from, double lower, double upper, out double clipped)
        {
            clipped = Math.Clamp(parameter, lower, upper);
            var slack = 16 * UnitRoundoff * (Math.Abs(map.Offset) + Math.Abs(map.Scale * from) + Math.Abs(parameter));
            return Math.Abs(parameter - clipped) <= slack;
        }
    }

    private static bool LiesOnCanalPatch(BSplineSurface patch, Controls leader, Point3d origin, double radius, int degree)
    {
        var points = patch.ControlPoints;
        var weights = patch.Weights;
        var x = new double[points.Length];
        var y = new double[x.Length];
        var z = new double[x.Length];
        var w = new double[x.Length];
        for (var i = 0; i < x.Length; i++)
        {
            w[i] = weights.IsEmpty ? 1 : weights[i];
            var value = points[i].OffsetFrom(origin).Scale(w[i]);
            (x[i], y[i], z[i]) = (value.X, value.Y, value.Z);
        }
        Polynomial Poly(double[] values) => new(patch.DegreeU, patch.DegreeV, values.AsSpan());
        var net = new Controls(Poly(x), Poly(y), Poly(z), Poly(w));
        var denominator = net.Weight.Multiply(leader.Weight);
        var dx = net.X.Multiply(leader.Weight).AddScaled(leader.X.Multiply(net.Weight), -1);
        var dy = net.Y.Multiply(leader.Weight).AddScaled(leader.Y.Multiply(net.Weight), -1);
        var dz = net.Z.Multiply(leader.Weight).AddScaled(leader.Z.Multiply(net.Weight), -1);
        var squaredDistance = dx.Multiply(dx).AddScaled(dy.Multiply(dy), 1).AddScaled(dz.Multiply(dz), 1);
        var residual = squaredDistance.AddScaled(denominator.Multiply(denominator), -radius * radius);

        var wm = net.Weight.MaximumAbsoluteCoefficient;
        var vm = leader.Weight.MaximumAbsoluteCoefficient;
        var xa = net.MaximumCoordinate + origin.MaximumMagnitude * wm;
        var ya = leader.MaximumCoordinate + origin.MaximumMagnitude * vm;
        var scale = xa * vm + wm * ya + radius * wm * vm;
        return WithinRoundoff(residual, scale * scale, 8 * (patch.DegreeU + degree + 1) * (patch.DegreeV + degree + 1) + 16);
    }

    internal static double[] SpanEnds(HomogeneousBSplineCurve curve) =>
        curve.Knots.Slice(curve.Degree, curve.ControlPoints.Length - curve.Degree + 1).ToArray().Distinct().ToArray();

    private static Controls ReadCurve(HomogeneousBSplineCurve curve, Point3d origin, bool alongV)
    {
        var points = curve.ControlPoints;
        var x = new double[points.Length];
        var y = new double[x.Length];
        var z = new double[x.Length];
        var w = new double[x.Length];
        var shift = origin.OffsetFrom(default);
        for (var i = 0; i < x.Length; i++)
        {
            w[i] = points[i].Weight;
            var point = points[i].Numerator.Subtract(shift.Scale(w[i]));
            (x[i], y[i], z[i]) = (point.X, point.Y, point.Z);
        }
        Polynomial Poly(double[] values) => new(alongV ? 0 : curve.Degree, alongV ? curve.Degree : 0, values.AsSpan());
        return new(Poly(x), Poly(y), Poly(z), Poly(w));
    }

    private static Polynomial Dot(Controls value, Vector3d direction) =>
        value.X.Scale(direction.X).AddScaled(value.Y, direction.Y).AddScaled(value.Z, direction.Z);

    private static Polynomial SquaredNorm(Controls value) =>
        value.X.Multiply(value.X).AddScaled(value.Y.Multiply(value.Y), 1).AddScaled(value.Z.Multiply(value.Z), 1);

    private static bool WithinRoundoff(Polynomial polynomial, double scale, int operations)
    {
        return double.IsFinite(scale) && polynomial.MaximumAbsoluteCoefficient <= CertifiedGeometry.Gamma(operations) * scale;
    }

    private readonly record struct Controls(Polynomial X, Polynomial Y, Polynomial Z, Polynomial Weight)
    {
        internal double MaximumCoordinate => Math.Max(X.MaximumAbsoluteCoefficient,
            Math.Max(Y.MaximumAbsoluteCoefficient, Z.MaximumAbsoluteCoefficient));
    }
}
