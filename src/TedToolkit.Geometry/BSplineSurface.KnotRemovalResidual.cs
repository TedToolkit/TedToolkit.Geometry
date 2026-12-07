// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts remove_one_knot in SolidCore's nurbs/srf_tool/p2.rs.

using ProjectiveControl = TedToolkit.Geometry.HomogeneousBSplineCurve.ProjectiveControl;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Estimates the maximum local control residual for removing one copy of an interior knot.</summary>
    /// <param name="axis">The direction of removal.</param>
    /// <param name="parameter">An existing knot strictly inside the selected active domain.</param>
    /// <param name="transverseControls">A range of control rows across the selected direction, or null for all rows.</param>
    /// <returns>The largest control residual across the selected rows. An empty row range yields zero.</returns>
    /// <remarks>Polynomial nets use Cartesian distance and rational nets use four-dimensional homogeneous distance.
    /// Use <see cref="RemoveKnotU"/> or <see cref="RemoveKnotV"/> to test against a model-space tolerance.</remarks>
    /// <exception cref="ArgumentException">The axis, knot or row range is invalid.</exception>
    /// <exception cref="ArithmeticException">The residual exceeds the finite double range.</exception>
    public double EstimateKnotRemovalResidual(SurfaceParameterAxis axis, double parameter, Range? transverseControls = null)
    {
        var alongU = axis switch
        {
            SurfaceParameterAxis.U => true,
            SurfaceParameterAxis.V => false,
            _ => throw new ArgumentOutOfRangeException(nameof(axis)),
        };
        var degree = alongU ? DegreeU : DegreeV;
        var knots = alongU ? _knotsU : _knotsV;
        var domain = alongU ? DomainU : DomainV;
        if (!(domain.Start < parameter && parameter < domain.End))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var span = SplineBasis.FindSpan(knots, degree, parameter);
        if (knots[span] != parameter)
            throw new ArgumentException("The selected parameter must be an existing knot.", nameof(parameter));

        var first = span - degree;
        var last = span - SplineKnots.CountCopiesEndingAt(knots, parameter, span);
        var offset = first - 1;
        var length = last - offset + 2;
        var across = alongU ? _countV : ControlPointCountU;
        var (start, count) = (transverseControls ?? Range.All).GetOffsetAndLength(across);
        Span<ProjectiveControl> controls = length <= 32 ? stackalloc ProjectiveControl[length] : new ProjectiveControl[length];
        Span<ProjectiveControl> work = length <= 32 ? stackalloc ProjectiveControl[length] : new ProjectiveControl[length];
        var maximum = 0d;
        for (var row = start; row < start + count; row++)
        {
            for (var i = 0; i < length; i++)
            {
                var index = alongU ? (offset + i) * _countV + row : row * _countV + offset + i;
                var point = _controlPoints[index];
                var value = new ProjectiveControl(ScaledNumber.From(point.X), ScaledNumber.From(point.Y), ScaledNumber.From(point.Z),
                    ScaledNumber.From(1));
                controls[i] = _weights.Length == 0 ? value : value.Scale(ScaledNumber.From(_weights[index]));
            }

            var (left, right, _, _) = SplineControlNet.RecoverKnotRemovalSides<ProjectiveControl>(
                knots, degree, controls, work, first, last, removed: 0, parameter, ProjectiveControl.Recover);
            var a = work[left - offset - 1];
            var b = work[right - offset + 1];
            var error = right < left ? a.Subtract(b) : controls[left - offset].Subtract(
                ProjectiveControl.Blend(a, b, parameter, knots[left], knots[left + degree + 1]));
            maximum = Math.Max(maximum, error.SquaredNorm().SquareRoot().ToDouble());
        }
        if (!double.IsFinite(maximum))
            throw new ArithmeticException("The knot-removal residual exceeds the finite double range.");
        return maximum;
    }
}
