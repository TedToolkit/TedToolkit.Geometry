// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the coupled outer and inner graph patches in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

internal sealed record SetbackCurvedGraphModel(SetbackAffinePatch[] Patches, DenseMatrix HeightEqualities,
    double[] HeightTargets, double[] SingularAngles, double[] CurvatureBounds)
{
    internal static SetbackCurvedGraphModel? Create(SetbackCurvedBoundary boundary, int degree)
    {
        var count = boundary.Rounds.Length;
        var terms = SetbackPolynomialBasis.ReadMonomials(degree);
        var patches = new SetbackAffinePatch[2 * count];
        var outer = new SetbackCurvedOuterPatch[count];
        var angles = new double[patches.Length];
        var curvature = new double[patches.Length];
        var free = terms.Length;
        for (var i = 0; i < count; i++)
        {
            var rows = SetbackCurvedPatchRows.Create(boundary, i, degree, free);
            var fitted = SetbackCurvedAdjacentColumns.Fit(boundary, i, rows);
            if (fitted is null)
                return null;
            free = rows.NextFreeVariable;
            outer[i] = fitted;
            patches[i] = fitted.Patch;
            angles[i] = -1;
            var side = boundary.Cycle[i];
            var next = boundary.Cycle[(i + 1) % count];
            curvature[i] = Math.Min(boundary.RoundCurvatures[side.RoundIndex],
                Math.Min(boundary.FaceCurvatures[side.FaceIndex], boundary.FaceCurvatures[next.FaceIndex]));
        }

        var equations = new DenseMatrix(8 * count, free);
        var targets = new double[equations.RowCount];
        for (var i = 0; i < count; i++)
        {
            var fitted = outer[i];
            for (var row = 0; row < fitted.HeightEqualities.RowCount; row++)
                fitted.HeightEqualities.GetRowSpan(row).CopyTo(equations.GetRowSpan(8 * i + row));
            fitted.HeightTargets.CopyTo(targets, 8 * i);
            patches[count + i] = SetbackGraphModel.CreateInteriorPatch(boundary.Domain, i, degree,
                terms, boundary.Center, boundary.Radius, boundary.AxisX, boundary.AxisY);
            angles[count + i] = SetbackGraphModel.ReadInteriorAngle(boundary.Domain, i, boundary.StartSides[i].InteriorDirection);
            curvature[count + i] = Math.Min(curvature[i], curvature[(i + count - 1) % count]);
        }
        return new(patches, equations, targets, angles, curvature);
    }
}
