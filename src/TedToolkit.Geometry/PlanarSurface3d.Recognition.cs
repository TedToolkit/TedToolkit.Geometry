// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Plane::is_nurb_surface_plane in surface/plane/p2.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class PlanarSurface3d
{
    /// <summary>Recognizes an orthogonal plane chart from a spline's derivatives and sampled positions.</summary>
    /// <param name="surface">The spline in its original U and V parameters.</param>
    /// <param name="plane">The recognized chart, or null when the geometric checks fail.</param>
    /// <param name="angleToleranceScale">A finite positive multiplier of the base angular tolerance of 0.0001 degrees.</param>
    /// <returns>Whether the corner tangent frames, interior normal, and sampled positions agree with a plane.</returns>
    /// <remarks>The construction places the origin using the final orthogonal axes so the lower domain
    /// corner stays fixed even when the input parameters are far from zero.</remarks>
    /// <exception cref="ArgumentNullException">The spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance multiplier is invalid.</exception>
    /// <exception cref="ArithmeticException">A required spline evaluation exceeds double precision.</exception>
    public static bool TryRecognize(BSplineSurface surface, [NotNullWhen(true)] out PlanarSurface3d? plane,
        double angleToleranceScale = 1)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(angleToleranceScale > 0 && double.IsFinite(angleToleranceScale)))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceScale));
        plane = null;
        var sineTolerance = Math.Sin(Math.Min(Math.PI / 2, angleToleranceScale * (Math.PI / 1_800_000)));
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var upper = surface.EvaluateWithDerivatives(u1, v1);
        var lower = surface.EvaluateWithDerivatives(u0, v0);
        if (!ReadAxes(upper.DerivativeU, upper.DerivativeV, sineTolerance, out _, out _, out var upperNormal) ||
            !ReadAxes(lower.DerivativeU, lower.DerivativeV, sineTolerance, out var u, out var v, out var normal) ||
            normal.Cross(upperNormal).Length > sineTolerance)
            return false;
        const SplineKnotSide left = SplineKnotSide.Left;
        if (!surface.TryEvaluateNormal(double.Lerp(u0, u1, .45), double.Lerp(v0, v1, .56), out var centerNormal, left, left) ||
            normal.Cross(centerNormal).Length > sineTolerance)
            return false;
        if (Math.Abs(u.Dot(v)) > Line3d.EffectiveZero && !normal.Cross(u).TryNormalizeDirection(out v))
            return false;
        var axisU = u.Scale(lower.DerivativeU.Length);
        var axisV = v.Scale(lower.DerivativeV.Length);
        if (!axisU.IsFinite || !axisV.IsFinite)
            return false;
        var origin = ScaledPosition(lower.Point)
            .Subtract(ScaledVector3d.From(axisU).Scale(ScaledNumber.From(u0)))
            .Subtract(ScaledVector3d.From(axisV).Scale(ScaledNumber.From(v0))).ToVector().AsPoint();
        if (!origin.IsFinite)
            return false;
        var candidate = new PlanarSurface3d(origin, axisU, axisV);
        var tolerance = 1e-6 * (1 + upper.Point.MaximumMagnitude);
        ReadOnlySpan<Point2d> samples =
        [
            new(.3, .4), new(.2, .1), new(.6, .4), new(.7, .7), new(.8, .9),
            new(.4, .6), new(.9, .2), new(.6, .1), new(.1, .8), new(1, 0),
        ];
        foreach (var sample in samples)
        {
            var a = double.Lerp(u0, u1, sample.X);
            var b = double.Lerp(v0, v1, sample.Y);
            if (candidate.Evaluate(a, b).OffsetFrom(surface.Evaluate(a, b)).Length > tolerance)
                return false;
        }
        plane = candidate;
        return true;
    }

    private static bool ReadAxes(Vector3d axisU, Vector3d axisV, double sineTolerance,
        out Vector3d u, out Vector3d v, out Vector3d normal)
    {
        u = v = normal = default;
        return axisU.TryNormalizeDirection(out u) && axisV.TryNormalizeDirection(out v) &&
            Math.Abs(u.Dot(v)) <= sineTolerance && u.Cross(v).TryNormalizeDirection(out normal);
    }
}
