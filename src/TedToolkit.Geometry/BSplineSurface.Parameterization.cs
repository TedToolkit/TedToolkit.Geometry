// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineSurface::Reparameterize, SwapUV, and Reverse in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Maps the active U and V domains independently by affine maps.</summary>
    /// <param name="domain">The target UV rectangle with finite positive width and height.</param>
    /// <returns>The reparameterized surface, or this instance when both domains already match.</returns>
    /// <remarks>Control points and weights are preserved. Exterior knots follow the same affine maps.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A target axis has nonpositive or nonfinite width.</exception>
    /// <exception cref="ArithmeticException">The map would merge distinct knots or exceed the finite knot range.</exception>
    public BSplineSurface Reparameterize(Bounds2d domain)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) &&
              domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain), "Use finite positive parameter widths.");

        var u = SplineKnots.MapAxis(_knotsU, DomainU, domain.U);
        var v = SplineKnots.MapAxis(_knotsV, DomainV, domain.V);
        return u == _knotsU && v == _knotsV
            ? this
            : CreateUnclamped(DegreeU, DegreeV, _controlPoints, u, v, _weights);
    }

    /// <summary>Returns the surface with the U and V parameters exchanged.</summary>
    /// <remarks>The control grid is transposed and the original partial derivatives exchange roles.</remarks>
    public BSplineSurface SwapUV()
    {
        var countU = ControlPointCountU;
        var points = new Point3d[_controlPoints.Length];
        var weights = new double[_weights.Length];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < _countV; j++)
            {
                var source = i * _countV + j;
                var target = j * countU + i;
                points[target] = _controlPoints[source];
                if (weights.Length != 0)
                    weights[target] = _weights[source];
            }

        return CreateUnclamped(DegreeV, DegreeU, points, _knotsV, _knotsU, weights);
    }

    /// <summary>Returns the surface traced in reverse along U.</summary>
    /// <remarks>U maps to a + b − U, where a and b are the outer U knots. The U partial changes sign.</remarks>
    /// <exception cref="ArithmeticException">The map would merge distinct knots.</exception>
    public BSplineSurface ReverseU() => ReverseAxis(alongU: true);

    /// <summary>Returns the surface traced in reverse along V.</summary>
    /// <remarks>V maps to a + b − V, where a and b are the outer V knots. The V partial changes sign.</remarks>
    /// <exception cref="ArithmeticException">The map would merge distinct knots.</exception>
    public BSplineSurface ReverseV() => ReverseAxis(alongU: false);

    private BSplineSurface ReverseAxis(bool alongU)
    {
        var countU = ControlPointCountU;
        var points = new Point3d[_controlPoints.Length];
        var weights = new double[_weights.Length];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < _countV; j++)
            {
                var source = alongU ? (countU - 1 - i) * _countV + j : i * _countV + (_countV - 1 - j);
                var target = i * _countV + j;
                points[target] = _controlPoints[source];
                if (weights.Length != 0)
                    weights[target] = _weights[source];
            }

        var u = alongU ? SplineKnots.ReverseKnots(_knotsU) : _knotsU;
        var v = alongU ? _knotsV : SplineKnots.ReverseKnots(_knotsV);
        return CreateUnclamped(DegreeU, DegreeV, points, u, v, weights);
    }

}
