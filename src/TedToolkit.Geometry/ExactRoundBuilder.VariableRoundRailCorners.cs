// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the planar affine case of the corner-free circular definition in fillet_standard_solver/p2.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadAffineRadiusLawAcrossKnots(BSplineCurve law, [NotNullWhen(true)] out BSplineCurve? affine)
    {
        affine = null;
        if (law is not { Degree: 1, IsClamped: true, ControlPoints.Length: > 2 } ||
            !law.Weights.IsEmpty && law.Weights.IndexOfAnyExcept(law.Weights[0]) >= 0)
            return false;

        var start = law.DomainStart;
        var end = law.DomainEnd;
        var first = law.ControlPoints[0].X;
        var last = law.ControlPoints[^1].X;
        if (!(start < end && first > 0 && last > 0))
            return false;

        var previous = start;
        for (var i = 1; i < law.ControlPoints.Length - 1; i++)
        {
            var station = law.Knots[i + 1];
            var radius = law.ControlPoints[i].X;
            if (!(previous < station && station < end) ||
                !ExactVectorAlignment.HaveSameAffineParameter(station, start, end, radius, first, last))
                return false;
            previous = station;
        }

        // At degree one with common weights, each knot cell linearly interpolates its adjacent controls.
        // This compact curve represents only the radius used for the chart. The authored law stays on the definition.
        affine = new(1, [new(first, 0, 0), new(last, 0, 0)], [start, start, end, end]);
        return true;
    }
}
