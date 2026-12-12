// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two-rail, no-end-derivative branch in nurbs/srf_adv/p{4,5}.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // The incoming rail clock precedes the fillet solver's output reversal.
    // This bounded form has two synchronized cubic polynomial rails and
    // quadratic, single-span circular sections.
    internal static BSplineSurface FitNativeCuspSkinBeforeReduction(ReadOnlySpan<BSplineCurve> sections,
        ReadOnlySpan<double> parameters, BSplineCurve first, BSplineCurve second)
    {
        const int degree = 3;
        const int acrossDegree = 2;
        const int acrossCount = 3;
        const double pruneWeight = 1e-3;
        if (sections.Length != parameters.Length || parameters.Length < degree + 1 ||
            first.Degree != degree || second.Degree != degree ||
            !first.Weights.IsEmpty || !second.Weights.IsEmpty || !first.Knots.SequenceEqual(second.Knots) ||
            first.DomainStart != parameters[0] || first.DomainEnd != parameters[^1])
            throw new ArgumentException("The native skin requires sections and two rails on a shared cubic clock.");

        var prepared = new BSplineCurve[sections.Length];
        var rational = false;
        for (var i = 0; i < sections.Length; i++)
        {
            var section = sections[i];
            if (section.Degree != acrossDegree || section.ControlPoints.Length != acrossCount ||
                !section.Knots.SequenceEqual(sections[0].Knots))
                throw new ArgumentException("The native skin requires compatible quadratic circular sections.");
            if (section.Weights is [var w0, var w1, var w2] &&
                Math.Max(w0, Math.Max(w1, w2)) - Math.Min(w0, Math.Min(w1, w2)) < pruneWeight)
                section = new(acrossDegree, section.ControlPoints, section.Knots);
            prepared[i] = section;
            rational |= !section.Weights.IsEmpty;
        }

        // interp_knot_vector first sums the three original sites, then divides.
        var interpolation = new double[parameters.Length + degree + 1];
        interpolation.AsSpan(0, degree + 1).Fill(parameters[0]);
        interpolation.AsSpan(parameters.Length, degree + 1).Fill(parameters[^1]);
        for (var i = 1; i < parameters.Length - degree; i++)
            interpolation[i + degree] = (parameters[i] + parameters[i + 1] + parameters[i + 2]) / degree;
        MergeNativeCuspSkinKnots(interpolation, first.Knots, degree, out var interiorInsertions, out var railInsertions);

        var fit = CreateLoftCollocation(parameters, interpolation, degree, rational, endDerivatives: false);
        for (var i = 0; i < prepared.Length; i++)
            SetLoftValue(fit, i, prepared[i], 1);
        var solved = new Point3d[prepared.Length];
        fit.Solve(solved);
        var middle = new BSplineCurve(degree, solved, interpolation, fit.Weights).InsertKnots(interiorInsertions);
        var minimum = first.InsertKnots(railInsertions);
        var maximum = second.InsertKnots(railInsertions);
        var count = middle.ControlPoints.Length;
        if (minimum.ControlPoints.Length != count || maximum.ControlPoints.Length != count)
            throw new ArithmeticException("The native knot merge gave different rail and interior lengths.");

        var net = new Point3d[count * acrossCount];
        var weights = rational ? new double[net.Length] : [];
        for (var i = 0; i < count; i++)
        {
            var slot = i * acrossCount;
            net[slot] = minimum.ControlPoints[i];
            net[slot + 1] = middle.ControlPoints[i];
            net[slot + 2] = maximum.ControlPoints[i];
            if (rational)
            {
                weights[slot] = 1;
                weights[slot + 1] = LoftControlWeight(middle, i);
                weights[slot + 2] = 1;
            }
        }
        return new(degree, acrossDegree, net, middle.Knots, sections[0].Knots, weights);
    }

    // Native merge_knot_vectors keeps the existing raw knot in each vector
    // when it compares close. Only insertions take the peer's exact value.
    private static void MergeNativeCuspSkinKnots(ReadOnlySpan<double> inside, ReadOnlySpan<double> rails, int degree,
        out double[] insideInsertions, out double[] railInsertions)
    {
        var insertInside = new List<double>();
        var insertRails = new List<double>();
        var i = degree + 1;
        var j = degree + 1;
        var endInside = inside.Length - degree - 1;
        var endRails = rails.Length - degree - 1;
        var tolerance = 1e-12 * (inside[^1] - inside[0]);
        while (i < endInside || j < endRails)
        {
            var a = inside[i];
            var b = rails[j];
            var beforeInside = i;
            var beforeRails = j;
            if (Math.Abs(a - b) < tolerance)
            {
                while (i < endInside && a == inside[i + 1])
                    i++;
                while (j < endRails && b == rails[j + 1])
                    j++;
                var am = i - beforeInside + 1;
                var bm = j - beforeRails + 1;
                for (var k = am; k < bm; k++)
                    insertInside.Add(b);
                for (var k = bm; k < am; k++)
                    insertRails.Add(a);
                i++;
                j++;
            }
            else if (a < b)
            {
                do
                {
                    insertRails.Add(a);
                    i++;
                } while (i < endInside && inside[i] == a);
            }
            else
            {
                do
                {
                    insertInside.Add(b);
                    j++;
                } while (j < endRails && rails[j] == b);
            }
        }
        insideInsertions = insertInside.ToArray();
        railInsertions = insertRails.ToArray();
    }
}
