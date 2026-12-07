// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts spline_line_derivatives in SolidCore's eval/plan/partials.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates the point and first three derivatives of the lifted UV line through (u, v).</summary>
    /// <param name="u">A parameter in the active U domain.</param>
    /// <param name="v">A parameter in the active V domain.</param>
    /// <param name="direction">The finite UV displacement per unit of the line parameter.</param>
    /// <param name="jet">The Cartesian point and three line derivatives on success, otherwise the default value.</param>
    /// <param name="sideU">The U limit at an interior U knot, or null to decline such a query.</param>
    /// <param name="sideV">The V limit at an interior V knot, or null to decline such a query.</param>
    /// <returns>True when the line jet can be evaluated on the selected spans.</returns>
    /// <remarks>Each endpoint uses its in-domain span even when the direction points outward.
    /// An interior knot uses the supplied side independently of the direction.</remarks>
    public bool TryEvaluateParameterLineJet(double u, double v, Vector2d direction, out CurveDerivatives3d jet,
        SplineKnotSide? sideU = null, SplineKnotSide? sideV = null) =>
        SplineParameterLineJet.TryEvaluate(new(this), u, v, direction, sideU, sideV, out jet);
}

public sealed partial class HomogeneousBSplineSurface
{
    /// <inheritdoc cref="BSplineSurface.TryEvaluateParameterLineJet"/>
    public bool TryEvaluateParameterLineJet(double u, double v, Vector2d direction, out CurveDerivatives3d jet,
        SplineKnotSide? sideU = null, SplineKnotSide? sideV = null) =>
        SplineParameterLineJet.TryEvaluate(new(this), u, v, direction, sideU, sideV, out jet);
}

public sealed partial class PeriodicSplineSurface3d
{
    /// <inheritdoc cref="BSplineSurface.TryEvaluateParameterLineJet"/>
    /// <remarks>The query is available when both axes of this wrapper are open.</remarks>
    public bool TryEvaluateParameterLineJet(double u, double v, Vector2d direction, out CurveDerivatives3d jet,
        SplineKnotSide? sideU = null, SplineKnotSide? sideV = null)
    {
        jet = default;
        return !IsPeriodicU && !IsPeriodicV && SplineParameterLineJet.TryEvaluate(ControlNet, u, v, direction, sideU, sideV, out jet);
    }
}

internal static class SplineParameterLineJet
{
    internal static bool TryEvaluate(CertifiedSplinePartials.Net net, double u, double v, Vector2d direction,
        SplineKnotSide? sideU, SplineKnotSide? sideV, out CurveDerivatives3d jet)
    {
        jet = default;
        if (!(double.IsFinite(direction.X) && double.IsFinite(direction.Y)) ||
            !AdmitsParameter(net.KnotsU, net.DegreeU, net.CountU, u, sideU) ||
            !AdmitsParameter(net.KnotsV, net.DegreeV, net.CountV, v, sideV))
            return false;

        Span<CertifiedSplinePartials.Partial> partials = stackalloc CertifiedSplinePartials.Partial[CertifiedSplinePartials.Count];
        if (!CertifiedSplinePartials.TryEvaluate(net, new(u, v), sideU ?? SplineKnotSide.Right,
                sideV ?? SplineKnotSide.Right, partials, maximumOrder: 3, certify: false))
            return false;

        var point = partials[0].Value.ToVector().AsPoint();
        Span<ScaledNumber> powersU = stackalloc ScaledNumber[4];
        Span<ScaledNumber> powersV = stackalloc ScaledNumber[4];
        powersU[0] = powersV[0] = ScaledNumber.From(1);
        var du = ScaledNumber.From(direction.X);
        var dv = ScaledNumber.From(direction.Y);
        Span<Vector3d> line = stackalloc Vector3d[3];
        for (var order = 1; order <= 3; order++)
        {
            powersU[order] = powersU[order - 1].Multiply(du);
            powersV[order] = powersV[order - 1].Multiply(dv);
            var sum = default(ScaledVector3d);
            for (var i = 0; i <= order; i++)
            {
                var j = order - i;
                var coefficient = ScaledNumber.From(RoundedBernstein.Binomial(order, i)).Multiply(powersU[i]).Multiply(powersV[j]);
                sum = sum.Add(partials[CertifiedSplinePartials.Index(i, j)].Value.Scale(coefficient));
            }
            line[order - 1] = sum.ToVector();
        }
        if (!point.IsFinite || !line[0].IsFinite || !line[1].IsFinite || !line[2].IsFinite)
            return false;
        jet = new(point, line[0], line[1], line[2]);
        return true;
    }

    private static bool AdmitsParameter(ReadOnlySpan<double> knots, int degree, int count, double parameter, SplineKnotSide? side) =>
        parameter >= knots[degree] && parameter <= knots[count] && double.IsFinite(parameter) &&
        (side is SplineKnotSide.Left or SplineKnotSide.Right ||
            side is null && knots[(degree + 1)..count].BinarySearch(parameter) < 0);
}
