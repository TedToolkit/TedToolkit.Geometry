// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the pseudo-box branch of nurbs/b_spline_curve/p2.rs::calculate_bounding_box_onto.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Encloses the active curve in a basis chosen from its control polygon.</summary>
    /// <remarks>The basis uses the largest triangle among up to seven controls. A single quadratic or cubic
    /// span is split once for tighter bounds. Uniform lines use their endpoints when four samples
    /// determine the curve, or its control polygon stays straight between the endpoints.</remarks>
    /// <exception cref="ArithmeticException">A control polygon coordinate or basis exceeds the finite range.</exception>
    public PseudoBox3d GetOrientedControlBounds() => GetSubdivisionControlBounds().Oriented;

    internal (Bounds3d AxisAligned, PseudoBox3d Oriented) GetSubdivisionControlBounds()
    {
        var bounds = new CurveEnclosureAccumulator(ChooseControlPolygonBasis());
        if (IsClamped && _controlPoints.Length == Degree + 1)
        {
            if (CanEncloseWithLineEndpoints())
            {
                bounds.IncludePosition(Evaluate(DomainStart));
                bounds.IncludePosition(Evaluate(DomainEnd));
                return (bounds.AxisAligned, bounds.Oriented);
            }

            var midpoint = new ParameterInterval(DomainStart, DomainEnd).Evaluate(.5);
            if (Degree is 2 or 3 && DomainStart < midpoint && midpoint < DomainEnd)
            {
                var (left, right) = Split(midpoint);
                foreach (var point in left.ControlPoints[..^1])
                    bounds.IncludePosition(point);
                foreach (var point in right.ControlPoints[1..])
                    bounds.IncludePosition(point);
                return (bounds.AxisAligned, bounds.Oriented);
            }
        }
        foreach (var point in _controlPoints)
            bounds.IncludePosition(point);
        return (bounds.AxisAligned, bounds.Oriented);
    }

    private PseudoBox3d ChooseControlPolygonBasis()
    {
        var count = _controlPoints.Length;
        var samples = Math.Min(7, count);
        var step = count / samples;
        var (first, second, third) = count switch
        {
            2 => (0, 0, 1),
            3 => (0, 1, 2),
            _ => (1, 2, 3),
        };
        if (count > 3)
        {
            var greatest = 0d;
            for (var i = 0; i < samples - 2; i++)
            {
                var origin = _controlPoints[i * step];
                for (var j = i + 1; j < samples - 1; j++)
                {
                    var a = _controlPoints[j * step].OffsetFrom(origin);
                    for (var k = j + 1; k < samples; k++)
                    {
                        var b = _controlPoints[k * step].OffsetFrom(origin);
                        var size = a.Cross(b).LengthSquared;
                        if (size > greatest)
                            (first, second, third, greatest) = (i, j, k, size);
                    }
                }
            }
        }

        var p = _controlPoints[first * step];
        var primary = _controlPoints[second * step].OffsetFrom(p);
        var reference = _controlPoints[third * step].OffsetFrom(p);
        if (!primary.IsFinite || !reference.IsFinite)
            throw new ArithmeticException("The control polygon basis exceeds the finite range.");
        if (reference.LengthSquared > primary.LengthSquared)
            (primary, reference) = (reference, primary);
        return primary.LengthSquared < Line3d.SquaredZero ? PseudoBox3d.Empty :
            CurveEnclosureAccumulator.MakeBasis(primary, reference);
    }
}
