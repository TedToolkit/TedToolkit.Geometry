// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the zero-tangent repair in nurbs/b_spline_surface_n_lib/p1.rs and p2.rs.

namespace TedToolkit.Geometry.Convert;

internal static partial class LegacySurfaceEvaluation
{
    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithLimitTangents(
        ISurface3d surface, Point2d uv, Bounds2d domain)
    {
        const SplineKnotSide side = SplineKnotSide.Right;
        var (point, du, dv) = EvaluateFirst(surface, uv, domain, side);
        var limit = 1e-11 * (1 + point.MaximumMagnitude);
        var lengthU = du.Length;
        var lengthV = dv.Length;
        var smallU = lengthU < limit;
        var smallV = lengthV < limit;
        if (!smallU && !smallV)
            return (point, du, dv);

        uv = Clamp(domain, uv);
        var jet = EvaluateJet(surface, uv, domain, side);
        var signU = uv.X > domain.U.Midpoint ? -1 : 1;
        var signV = uv.Y > domain.V.Midpoint ? -1 : 1;
        var fixedTangent = true;
        if (smallU)
            fixedTangent = TrySetLimit(ref du, jet.DerivativeUV, signV, jet.DerivativeUU, signU, limit);
        if (smallV)
            fixedTangent = TrySetLimit(ref dv, jet.DerivativeUV, signU, jet.DerivativeVV, signV, limit);
        if (fixedTangent)
            return (point, du, dv);

        // At a higher-order zero, sample toward the center along the better tangent, then along the diagonals.
        Span<Vector2d> directions = [lengthU < lengthV ? new(0, signV) : new(signU, 0),
            new(1, 1), new(-1, -1), new(-1, 1), new(1, -1)];
        for (var step = 1e-6; step < 0.1;)
        {
            step *= 10;
            foreach (var direction in directions)
            {
                var at = Clamp(domain, uv.Along(direction, step));
                try
                {
                    var (_, nearbyU, nearbyV) = EvaluateFirst(surface, at, domain, side);
                    var nearbyLengthU = nearbyU.Length;
                    var nearbyLengthV = nearbyV.Length;
                    if (nearbyLengthU >= limit && nearbyLengthV >= limit)
                        return (point, smallU ? nearbyU.Scale(1.1 * limit / nearbyLengthU) : du,
                            smallV ? nearbyV.Scale(1.1 * limit / nearbyLengthV) : dv);
                }
                catch (ArithmeticException)
                {
                    continue;
                }
            }
        }
        throw new ArithmeticException("The archived spline has no usable first partials at these parameters.");
    }

    private static bool TrySetLimit(ref Vector3d tangent, Vector3d mixed, int mixedSign, Vector3d pure, int pureSign, double limit)
    {
        var mixedLength = mixed.Length;
        if (mixedLength > limit)
        {
            tangent = mixed.Scale(mixedSign * 1.1 * limit / mixedLength);
            return true;
        }
        var pureLength = pure.Length;
        if (!(pureLength > limit))
            return false;
        tangent = pure.Scale(pureSign * 1.1 * limit / pureLength);
        return true;
    }
}
