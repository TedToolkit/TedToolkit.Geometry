// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded spline-support path in curve/crv_on_surf.rs::evaluate.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    internal Point3d EvaluateNativeDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side)
    {
        var order = derivatives.Length;
        Span<Vector3d> uvDerivatives = stackalloc Vector3d[3];
        // The UV B-spline's native zero-order entry uses its point evaluator.
        // Native NL_LEFT selects the span starting at a knot (managed Right).
        var uv = order == 0
            ? ParameterCurve.Evaluate(parameter, SplineKnotSide.Right)
            : ParameterCurve.EvaluateDerivatives(parameter, uvDerivatives[..order], side);
        var knotsU = Surface.KnotsU;
        var knotsV = Surface.KnotsV;
        var u = Math.Clamp(uv.X, knotsU[0], knotsU[^1]);
        var v = Math.Clamp(uv.Y, knotsV[0], knotsV[^1]);
        RequireRegularEndSpan(knotsU, Surface.DegreeU, u);
        RequireRegularEndSpan(knotsV, Surface.DegreeV, v);

        // Use the original side for both surface axes, including for a point.
        // Evaluate the end spans as needed within the full exterior knot domain.
        Span<Vector3d> partials = stackalloc Vector3d[9];
        var position = Surface.EvaluateContinuedEndSpans(u, v, order, partials, side, side);
        if (order == 0)
            return position;

        var first = uvDerivatives[0];
        var second = order >= 2 ? uvDerivatives[1] : default;
        var third = order == 3 ? uvDerivatives[2] : default;
        var jet = ComposeSurfaceJet(position, order, partials,
            new(u, side, first.X, second.X, third.X), new(v, side, first.Y, second.Y, third.Y));
        derivatives[0] = jet.FirstDerivative;
        if (order >= 2)
            derivatives[1] = jet.SecondDerivative;
        if (order == 3)
            derivatives[2] = jet.ThirdDerivative!.Value;
        return position;
    }

    private static void RequireRegularEndSpan(ReadOnlySpan<double> knots, int degree, double parameter)
    {
        var end = knots.Length - degree - 1;
        // Native find_span bypasses narrow terminal spans at or beyond the active endpoints.
        // The managed continued evaluator uses those spans, so the dispatcher refuses that case.
        const double nativeEndpointTolerance = 1e-12;
        if (end > degree + 1 &&
            (parameter <= knots[degree] && knots[degree + 1] < knots[degree] + nativeEndpointTolerance ||
             parameter >= knots[end] && knots[end] < knots[end - 1] + nativeEndpointTolerance))
            throw new NotSupportedException("The native surface knot search skips the terminal span at this parameter.");
    }
}
