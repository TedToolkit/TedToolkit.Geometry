// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts split_clamped in SolidCore's curve/spline_projection.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Splits a clamped spline at existing knots to bound the control count of each piece.</summary>
    /// <param name="maximumControls">The maximum controls per piece, at least the degree plus one.</param>
    /// <returns>Exact pieces in source parameter order. The pieces retain the original degree and knots between cuts.</returns>
    /// <remarks>Adjacent pieces share the same refined control at a continuous cut. At a positional break the two end controls remain distinct.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The control budget is smaller than one span.</exception>
    /// <exception cref="InvalidOperationException">The endpoints are not clamped.</exception>
    /// <exception cref="ArithmeticException">Refining the controls exceeds the available precision.</exception>
    public BSplineCurve[] SplitByControlBudget(int maximumControls)
    {
        ArgumentOutOfRangeException.ThrowIfLessThanOrEqual(maximumControls, Degree);
        if (!IsClamped)
            throw new InvalidOperationException("Splitting for a control budget requires clamped endpoints.");

        var cuts = new List<double>();
        var insertions = new List<double>();
        var controlsInPiece = Degree + 1;
        for (var first = Degree + 1; first < ControlPoints.Length;)
        {
            var parameter = Knots[first];
            var next = first + 1;
            while (next < ControlPoints.Length && Knots[next] == parameter)
                next++;
            var multiplicity = next - first;
            if (multiplicity > Degree || multiplicity > maximumControls - controlsInPiece)
            {
                cuts.Add(parameter);
                for (var added = multiplicity; added < Degree; added++)
                    insertions.Add(parameter);
                controlsInPiece = Degree + 1;
            }
            else
            {
                controlsInPiece += multiplicity;
            }
            first = next;
        }
        if (cuts.Count == 0)
            return [this];

        // Refine the whole net before extracting any piece so adjacent endpoints reuse one control.
        var refined = InsertKnots(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(insertions));
        var pieces = new BSplineCurve[cuts.Count + 1];
        var firstControl = 0;
        var firstInteriorKnot = Degree + 1;
        var start = DomainStart;
        for (var i = 0; i < pieces.Length; i++)
        {
            var end = i < cuts.Count ? cuts[i] : DomainEnd;
            var endControl = firstInteriorKnot;
            while (refined.Knots[endControl] < end)
                endControl++;
            var endKnots = endControl;
            while (endKnots < refined.Knots.Length && refined.Knots[endKnots] == end)
                endKnots++;

            var interior = refined.Knots[firstInteriorKnot..endControl];
            var knots = new double[2 * (Degree + 1) + interior.Length];
            knots.AsSpan(0, Degree + 1).Fill(start);
            interior.CopyTo(knots.AsSpan(Degree + 1));
            knots.AsSpan(knots.Length - Degree - 1).Fill(end);
            var weights = refined.Weights;
            pieces[i] = FromControlNet(Degree, refined.ControlPoints[firstControl..endControl], knots,
                weights.IsEmpty ? default : weights[firstControl..endControl]);

            firstControl = endControl - (endKnots - endControl == Degree ? 1 : 0);
            firstInteriorKnot = endKnots;
            start = end;
        }
        return pieces;
    }
}
