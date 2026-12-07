// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_SrfEvalPtDerivsUnbounded and EvaluatePointOnExtendedSurface in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates a point, extending open boundaries or wrapping smooth seams as needed.</summary>
    /// <param name="u">A finite U parameter.</param>
    /// <param name="v">A finite V parameter.</param>
    /// <param name="mode">The construction at open edges. The default is the native ruled extension.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or the extension mode is invalid.</exception>
    /// <exception cref="ArithmeticException">The required extension or evaluation is outside the finite range.</exception>
    public Point3d EvaluateExtended(double u, double v, SurfaceExtensionMode mode = SurfaceExtensionMode.Ruled) =>
        EvaluateExtendedDerivatives(u, v, 0, [], mode);

    /// <summary>Evaluates the point and partials through the specified total order on an extended surface.</summary>
    /// <param name="u">A finite U parameter.</param>
    /// <param name="v">A finite V parameter.</param>
    /// <param name="maxTotalOrder">The nonnegative maximum sum of the U and V derivative orders.</param>
    /// <param name="derivatives">The packed partial derivatives in U-major order with the position omitted.</param>
    /// <param name="mode">The construction at open edges. The default is the native ruled extension.</param>
    /// <returns>The evaluated point. Extra destination entries are left untouched.</returns>
    /// <remarks>
    /// The partial order is the same as in <see cref="EvaluateDerivatives(double,double,int,Span{Vector3d},SplineKnotSide,SplineKnotSide)"/>.
    /// Open U edges are extended before open V edges. Smoothly closed axes wrap at the original seam.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, derivative order, or mode is invalid.</exception>
    /// <exception cref="ArgumentException">The derivative destination is too short.</exception>
    /// <exception cref="ArithmeticException">The required extension or derivative evaluation is outside the finite range.</exception>
    public Point3d EvaluateExtendedDerivatives(double u, double v, int maxTotalOrder, Span<Vector3d> derivatives,
        SurfaceExtensionMode mode = SurfaceExtensionMode.Ruled)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        ArgumentOutOfRangeException.ThrowIfNegative(maxTotalOrder);
        ValidateSurfaceExtensionMode(mode);
        var grid = new SurfaceDerivativeGrid(maxTotalOrder, maxTotalOrder, true);
        if (grid.Count - 1 > derivatives.Length)
            throw new ArgumentException("The destination does not hold every requested partial.", nameof(derivatives));

        var uRange = DomainU;
        var vRange = DomainV;
        if ((u < uRange.Start || u > uRange.End) && HasSmoothExtensionSeam(alongU: true))
            u = WrapExtendedParameter(u, uRange);
        if ((v < vRange.Start || v > vRange.End) && HasSmoothExtensionSeam(alongU: false))
            v = WrapExtendedParameter(v, vRange);
        var extended = ExtendEvaluationAxis(u, SurfaceParameterAxis.U, mode).ExtendEvaluationAxis(v, SurfaceParameterAxis.V, mode);
        // Knot snapping can leave the requested sample just beyond the new end.
        // The endpoint polynomial supplies that last sliver, as in the native evaluator.
        return extended.EvaluateDerivativeGridCore(u, v, grid, SplineKnotSide.Right, SplineKnotSide.Right, derivatives, []);
    }

    private BSplineSurface ExtendEvaluationAxis(double parameter, SurfaceParameterAxis axis, SurfaceExtensionMode mode)
    {
        var surface = this;
        while (true)
        {
            var domain = axis == SurfaceParameterAxis.U ? surface.DomainU : surface.DomainV;
            if (domain.Start <= parameter && parameter <= domain.End)
                return surface;
            var atStart = parameter < domain.Start;
            var boundary = atStart ? domain.Start : domain.End;
            var distance = parameter - boundary;
            var step = .9 * (domain.End - domain.Start);
            if (Math.Abs(distance) <= step)
                return surface.ExtendToParameter(parameter, axis, mode);
            var next = boundary + Math.CopySign(step, distance);
            if (next == boundary)
                throw new ArithmeticException("An extended evaluation stage cannot be represented.");
            surface = surface.ExtendToParameter(next, axis, mode);
        }
    }

    private bool HasSmoothExtensionSeam(bool alongU)
    {
        var fixedRange = alongU ? DomainU : DomainV;
        var knots = alongU ? _knotsV : _knotsU;
        var degree = alongU ? DegreeV : DegreeU;
        var distanceTolerance = ScaledNumber.From(1e-7);
        var angularChord = 2 * Math.Sin(.05);
        for (var span = degree; span < knots.Length - degree - 1; span++)
        {
            var first = knots[span];
            var last = knots[span + 1];
            if (first == last)
                continue;
            for (var i = 0; i <= degree; i++)
            {
                var sample = i == degree ? last : first + (last - first) * (i / (double)degree);
                var side = i == degree ? SplineKnotSide.Left : SplineKnotSide.Right;
                var a = alongU ? new Point2d(fixedRange.Start, sample) : new(sample, fixedRange.Start);
                var b = alongU ? new Point2d(fixedRange.End, sample) : new(sample, fixedRange.End);
                var sideU = alongU ? SplineKnotSide.Right : side;
                var sideV = alongU ? side : SplineKnotSide.Right;
                var p = ReadScaledSurfaceTangents(a.X, a.Y, sideU, sideV, out var pU, out var pV);
                var q = ReadScaledSurfaceTangents(b.X, b.Y, sideU, sideV, out var qU, out var qV);
                var firstTangent = (alongU ? pU : pV).Coordinates;
                var secondTangent = (alongU ? qU : qV).Coordinates;
                if (!PositionOffset(p, q).Length.MagnitudeWithin(distanceTolerance) || firstTangent.IsZero ||
                    secondTangent.IsZero ||
                    firstTangent.Unit(firstTangent.Length).Subtract(secondTangent.Unit(secondTangent.Length)).Length > angularChord)
                    return false;
            }
        }
        return true;
    }

    private static double WrapExtendedParameter(double value, (double Start, double End) domain)
    {
        var atStart = value < domain.Start;
        var boundary = atStart ? domain.Start : domain.End;
        var distance = value - boundary;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The periodic parameter shift exceeds the finite range.");
        var remainder = distance % (domain.End - domain.Start);
        return remainder == 0 ? boundary : (atStart ? domain.End : domain.Start) + remainder;
    }
}
