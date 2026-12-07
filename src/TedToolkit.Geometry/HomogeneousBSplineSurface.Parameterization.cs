// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts reverse, reparam and swap_uv in SolidCore's surface spline modules.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineSurface
{
    /// <summary>Maps both active axes affinely while retaining the four-dimensional control net.</summary>
    /// <param name="domain">The target rectangle of finite positive width and height.</param>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A mapped knot is nonfinite or distinct knots would coincide.</exception>
    public HomogeneousBSplineSurface Reparameterize(Bounds2d domain)
    {
        if (!(domain.Width > 0 && domain.Height > 0 && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        var u = SplineKnots.MapAxis(_knotsU, DomainU, domain.U);
        var v = SplineKnots.MapAxis(_knotsV, DomainV, domain.V);
        return u == _knotsU && v == _knotsV ? this : new(DegreeU, DegreeV, _controls, u, v);
    }

    /// <summary>Reverses one axis by reflecting its outer knot interval and reversing the corresponding control lines.</summary>
    /// <param name="axis">The parameter direction to reverse.</param>
    /// <exception cref="ArgumentOutOfRangeException">The axis is invalid.</exception>
    /// <exception cref="ArithmeticException">Distinct knots would coincide after reflection.</exception>
    public HomogeneousBSplineSurface Reverse(SurfaceParameterAxis axis)
    {
        var alongU = IsAlongU(axis);
        var knots = SplineKnots.ReverseKnots(alongU ? _knotsU : _knotsV);
        var countU = _controls.Length / _countV;
        var controls = new HomogeneousPoint3d[_controls.Length];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < _countV; j++)
                controls[i * _countV + j] = _controls[alongU ? (countU - 1 - i) * _countV + j : i * _countV + _countV - 1 - j];
        return new(DegreeU, DegreeV, controls, alongU ? knots : _knotsU, alongU ? _knotsV : knots);
    }

    /// <summary>Exchanges the U and V degrees, knots and control directions.</summary>
    public HomogeneousBSplineSurface SwapUV()
    {
        var countU = _controls.Length / _countV;
        var controls = new HomogeneousPoint3d[_controls.Length];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < _countV; j++)
                controls[j * countU + i] = _controls[i * _countV + j];
        return new(DegreeV, DegreeU, controls, _knotsV, _knotsU);
    }
}
