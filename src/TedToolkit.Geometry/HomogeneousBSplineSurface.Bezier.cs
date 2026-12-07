// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the directional Bézier surface operations in SolidCore's nurbs/bezier.rs.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineSurface
{
    /// <summary>Raises the degree of a clamped single-span direction while preserving the homogeneous surface.</summary>
    /// <param name="axis">The Bézier parameter direction. The other direction can have multiple spans.</param>
    /// <param name="targetDegree">The desired degree, at least the current degree in this direction.</param>
    /// <exception cref="ArgumentException">The direction is invalid, has more than one span, or has unclamped ends.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The target degree is too low or the net would be too large.</exception>
    /// <exception cref="ArithmeticException">An elevated control exceeds the finite range.</exception>
    public HomogeneousBSplineSurface ElevateBezierDegree(SurfaceParameterAxis axis, int targetDegree)
    {
        var (degree, count, start, end) = ReadBezierDirection(axis);
        ArgumentOutOfRangeException.ThrowIfLessThan(targetDegree, degree);
        if (targetDegree == degree)
            return this;
        if (2L * (targetDegree + 1L) > Array.MaxLength || count * (targetDegree + 1L) > Array.MaxLength)
            throw new ArgumentOutOfRangeException(nameof(targetDegree));

        return TransformBezierStrip(axis, degree, count, targetDegree, start, end,
            controls => Bezier.ElevateDegree(controls, targetDegree));
    }

    /// <summary>Creates the adjacent surface strip by continuing its Bézier polynomials.</summary>
    /// <param name="axis">A clamped single-span parameter direction.</param>
    /// <param name="end">The boundary to continue beyond.</param>
    /// <returns>The continued strip on an adjacent interval of equal parameter width.</returns>
    /// <exception cref="ArgumentException">The direction or end is invalid, or the direction lacks a clamped single span.</exception>
    /// <exception cref="ArithmeticException">The adjacent interval or a control cannot be represented.</exception>
    public HomogeneousBSplineSurface ContinueBezierStrip(SurfaceParameterAxis axis, CurveEnd end)
    {
        var (degree, count, start, stop) = ReadBezierDirection(axis);
        var width = stop - start;
        var (lower, upper) = end switch
        {
            CurveEnd.Start => (start - width, start),
            CurveEnd.End => (stop, stop + width),
            _ => throw new ArgumentOutOfRangeException(nameof(end)),
        };
        if (!(lower < upper && double.IsFinite(upper - lower)))
            throw new ArithmeticException("The adjacent Bézier interval is outside the finite parameter range.");

        return TransformBezierStrip(axis, degree, count, degree, lower, upper, controls => Bezier.Continue(controls, end));
    }

    /// <summary>Reflects each homogeneous control polygon in its endpoint control along a Bézier direction.</summary>
    /// <param name="axis">A clamped single-span parameter direction.</param>
    /// <param name="end">The boundary supplying the reflection centers.</param>
    /// <returns>The reflected control net in the original parameter domain.</returns>
    /// <exception cref="ArgumentException">The direction or end is invalid, or the direction lacks a clamped single span.</exception>
    /// <exception cref="ArithmeticException">A reflected control exceeds the finite range.</exception>
    public HomogeneousBSplineSurface ReflectBezierStrip(SurfaceParameterAxis axis, CurveEnd end)
    {
        var (degree, count, start, stop) = ReadBezierDirection(axis);
        return TransformBezierStrip(axis, degree, count, degree, start, stop, controls => Bezier.ReflectInEndpoint(controls, end));
    }

    private (int Degree, int TransverseCount, double Start, double End) ReadBezierDirection(SurfaceParameterAxis axis)
    {
        var (degree, knots, count) = axis switch
        {
            SurfaceParameterAxis.U => (DegreeU, _knotsU, _countV),
            SurfaceParameterAxis.V => (DegreeV, _knotsV, _controls.Length / _countV),
            _ => throw new ArgumentOutOfRangeException(nameof(axis)),
        };
        if (knots.Length != 2L * (degree + 1) || knots[degree] != knots[0] || knots[degree + 1] != knots[^1])
            throw new ArgumentException("The selected direction requires a clamped single span.", nameof(axis));
        return (degree, count, knots[0], knots[^1]);
    }

    private HomogeneousBSplineSurface TransformBezierStrip(SurfaceParameterAxis axis, int degree, int transverseCount,
        int targetDegree, double start, double end, Func<HomogeneousPoint3d[], HomogeneousPoint3d[]> transform)
    {
        var alongU = axis == SurfaceParameterAxis.U;
        var source = new HomogeneousPoint3d[degree + 1];
        var targetWidth = targetDegree + 1;
        var controls = new HomogeneousPoint3d[targetWidth * transverseCount];
        for (var i = 0; i < transverseCount; i++)
        {
            for (var j = 0; j < source.Length; j++)
                source[j] = _controls[alongU ? j * transverseCount + i : i * source.Length + j];
            var row = transform(source);
            for (var j = 0; j < row.Length; j++)
                controls[alongU ? j * transverseCount + i : i * targetWidth + j] = row[j];
        }

        var knots = new double[2 * targetWidth];
        knots.AsSpan(0, targetWidth).Fill(start);
        knots.AsSpan(targetWidth).Fill(end);
        return alongU ? new(targetDegree, DegreeV, controls, knots, _knotsV)
            : new(DegreeU, targetDegree, controls, _knotsU, knots);
    }
}
