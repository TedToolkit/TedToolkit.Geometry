// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent-plane height series in SolidCore's geom/form_fill/linkage.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class SurfaceLinkageJet
{
    private const int SeriesLength = MaximumOrder + 1;
    private static ReadOnlySpan<double> Factorials => [1, 1, 2, 6, 24];

    /// <summary>Constructs a height jet from exact Cartesian partial derivatives at one parameter.</summary>
    /// <param name="partials">U-major triangular partials with position omitted and V varying fastest. At order two the order is V, VV, U, UV, UU.</param>
    /// <param name="normal">The unit surface normal, with the desired orientation.</param>
    /// <param name="leavingTangent">A unit tangent pointing across the seam in the desired direction.</param>
    /// <param name="order">The highest requested total order, from two through four.</param>
    /// <param name="jet">The finite height jet on success.</param>
    /// <returns>False for incomplete or nonfinite input, a singular chart, or nonfinite height forms.</returns>
    public static bool TryCreate(ReadOnlySpan<Vector3d> partials, Vector3d normal, Vector3d leavingTangent, int order,
        [NotNullWhen(true)] out SurfaceLinkageJet? jet)
    {
        jet = null;
        if (order is < 2 or > MaximumOrder || partials.Length < PartialCount(order) || !normal.IsFinite || !leavingTangent.IsFinite)
            return false;
        foreach (var partial in partials[..PartialCount(order)])
            if (!partial.IsFinite)
                return false;

        var su = partials[order];
        var sv = partials[0];
        var e = su.LengthSquared;
        var f = su.Dot(sv);
        var g = sv.LengthSquared;
        var determinant = e * g - f * f;
        if (!(Math.Min(e, g) > 1e-20 * Math.Max(e, g) && determinant > 1e-12 * e * g))
            return false;

        var seam = normal.Cross(leavingTangent);
        ReadOnlySpan<double> nodes = [0, 1, -1, 2, -2];
        Span<double> heights = stackalloc double[SeriesLength * SeriesLength];
        for (var i = 0; i <= order; i++)
            if (!TryReadHeights(partials, new(su, sv, e, f, g, determinant), normal, seam.Add(leavingTangent.Scale(nodes[i])),
                order, heights.Slice(i * SeriesLength, SeriesLength)))
                return false;

        Span<double> forms = stackalloc double[FormStart(MaximumOrder + 1)];
        Span<double> observations = stackalloc double[SeriesLength];
        for (var m = 2; m <= order; m++)
        {
            for (var i = 0; i <= m; i++)
                observations[i] = heights[i * SeriesLength + m];
            var coefficients = forms.Slice(FormStart(m), m + 1);
            InterpolatePolynomial(nodes[..(m + 1)], observations[..(m + 1)], coefficients);
            if (!AllFinite(coefficients))
                return false;
        }
        jet = new(order, forms[..FormStart(order + 1)]);
        return true;
    }

    /// <summary>Evaluates an available exact surface derivative table and constructs its height jet.</summary>
    /// <param name="surface">An analytic primitive, planar surface, placed revolution, or spline with exact partials.</param>
    /// <param name="parameter">The parameter on the surface.</param>
    /// <param name="normal">The directed unit surface normal.</param>
    /// <param name="leavingTangent">The unit tangent across the seam.</param>
    /// <param name="order">The highest requested total order, from two through four.</param>
    /// <param name="jet">The finite height jet on success.</param>
    /// <param name="sideU">The derivative limit at an interior knot in U.</param>
    /// <param name="sideV">The derivative limit at an interior knot in V.</param>
    /// <returns>False when the surface derivatives are unavailable or the height jet cannot be constructed.</returns>
    public static bool TryCreate(ISurface3d surface, Point2d parameter, Vector3d normal, Vector3d leavingTangent, int order,
        [NotNullWhen(true)] out SurfaceLinkageJet? jet, SplineKnotSide sideU = SplineKnotSide.Right,
        SplineKnotSide sideV = SplineKnotSide.Right)
    {
        jet = null;
        if (order is < 2 or > MaximumOrder || !parameter.IsFinite || sideU is not (SplineKnotSide.Left or SplineKnotSide.Right) ||
            sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            return false;
        Span<Vector3d> partials = stackalloc Vector3d[PartialCount(order)];
        var (u, v) = parameter;
        try
        {
            switch (surface)
            {
                case PlanarSurface3d plane:
                    plane.EvaluateDerivatives(u, v, order, partials);
                    break;
                case BSplineSurface spline:
                    spline.EvaluateDerivatives(u, v, order, partials, sideU, sideV);
                    break;
                case HomogeneousBSplineSurface spline:
                    spline.EvaluateDerivatives(u, v, order, partials, sideU, sideV);
                    break;
                case BallPatchSurface3d ball:
                    ball.Spline.EvaluateDerivatives(u, v, order, partials, sideU, sideV);
                    break;
                case PeriodicSplineSurface3d periodic:
                    periodic.EvaluateDerivatives(u, v, order, partials, sideU, sideV);
                    break;
                case PlacedRevolutionSurface3d revolution:
                    revolution.EvaluateDerivatives(u, v, order, partials, revolution.ProfileParameterFirst ? sideU : sideV);
                    break;
                case CylinderSurface3d cylinder:
                    RadialSurfaceEvaluation.ReadLinearPartials(cylinder.Frame, u, v, cylinder.Radius, 0, order, partials);
                    break;
                case ConeSurface3d cone:
                    RadialSurfaceEvaluation.ReadLinearPartials(cone.Frame, u, v, cone.RadiusAtOrigin, cone.Slope, order, partials);
                    break;
                case SphereSurface3d sphere:
                    RadialSurfaceEvaluation.ReadCircularPartials(sphere.Frame, u, v, 0, sphere.Radius, order, partials);
                    break;
                case TorusSurface3d torus:
                    RadialSurfaceEvaluation.ReadCircularPartials(torus.Frame, u, v + torus.TubeStartRadians,
                        torus.MajorRadius, torus.MinorRadius, order, partials);
                    break;
                default:
                    return false;
            }
            return TryCreate(partials, normal, leavingTangent, order, out jet);
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadHeights(ReadOnlySpan<Vector3d> partials, TangentMetric metric, Vector3d normal, Vector3d direction,
        int order, Span<double> heights)
    {
        Span<double> du = stackalloc double[SeriesLength], dv = stackalloc double[SeriesLength];
        du.Clear();
        dv.Clear();
        var tangentDirection = direction.Subtract(normal.Scale(direction.Dot(normal)));
        for (var k = 1; k <= order; k++)
        {
            // Invert one more coefficient of the surface's projection into the tangent plane.
            var have = ComposeCoefficient(partials, du, dv, order, k);
            var want = k == 1 ? tangentDirection : default;
            var correction = want.Subtract(have.Subtract(normal.Scale(have.Dot(normal))));
            (du[k], dv[k]) = metric.Resolve(correction);
            heights[k] = Factorials[k] * normal.Dot(have.Add(metric.U.Scale(du[k])).Add(metric.V.Scale(dv[k])));
            if (!double.IsFinite(heights[k]))
                return false;
        }
        return true;
    }

    private static Vector3d ComposeCoefficient(ReadOnlySpan<Vector3d> partials, ReadOnlySpan<double> du,
        ReadOnlySpan<double> dv, int order, int coefficient)
    {
        Span<double> u = stackalloc double[SeriesLength * SeriesLength], v = stackalloc double[SeriesLength * SeriesLength];
        ReadPowers(du, coefficient, u);
        ReadPowers(dv, coefficient, v);
        var result = default(Vector3d);
        var index = 0;
        for (var i = 0; i <= order; i++)
        for (var j = i == 0 ? 1 : 0; j <= order - i; j++)
        {
            var derivative = partials[index++];
            if (i + j > coefficient)
                continue;
            var term = 0d;
            for (var k = 0; k <= coefficient; k++)
                term += u[i * SeriesLength + k] * v[j * SeriesLength + coefficient - k];
            result = result.Add(derivative.Scale(term / (Factorials[i] * Factorials[j])));
        }
        return result;
    }

    private static void ReadPowers(ReadOnlySpan<double> series, int order, Span<double> powers)
    {
        powers.Clear();
        powers[0] = 1;
        for (var exponent = 1; exponent <= order; exponent++)
        for (var coefficient = exponent; coefficient <= order; coefficient++)
        {
            var value = 0d;
            for (var k = 0; k < coefficient; k++)
                value += powers[(exponent - 1) * SeriesLength + k] * series[coefficient - k];
            powers[exponent * SeriesLength + coefficient] = value;
        }
    }

    private static void InterpolatePolynomial(ReadOnlySpan<double> nodes, Span<double> values, Span<double> coefficients)
    {
        for (var level = 1; level < nodes.Length; level++)
            for (var i = nodes.Length - 1; i >= level; i--)
                values[i] = (values[i] - values[i - 1]) / (nodes[i] - nodes[i - level]);

        coefficients.Clear();
        for (var i = nodes.Length - 1; i >= 0; i--)
        {
            var node = nodes[i];
            for (var k = coefficients.Length - 1; k > 0; k--)
                coefficients[k] = coefficients[k - 1] - node * coefficients[k];
            coefficients[0] = values[i] - node * coefficients[0];
        }
    }

    private static int PartialCount(int order) => (order + 1) * (order + 2) / 2 - 1;

    private readonly record struct TangentMetric(Vector3d U, Vector3d V, double E, double F, double G, double Determinant)
    {
        internal (double U, double V) Resolve(Vector3d correction)
        {
            var u = correction.Dot(U);
            var v = correction.Dot(V);
            return ((G * u - F * v) / Determinant, (E * v - F * u) / Determinant);
        }
    }
}
