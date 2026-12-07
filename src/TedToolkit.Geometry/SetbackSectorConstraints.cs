// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curvature preparation and sector conditions in SolidCore's blend/blend_setback/convexity.rs.

namespace TedToolkit.Geometry;

internal sealed record SetbackSectorPieces(double[] Angles, double Scale, BernsteinTensor[][] Fixed, BernsteinTensor[][] Free);

internal readonly record struct SetbackSectorPatch(SetbackSectorPieces Pieces, double Orientation, double InsideMargin);

internal static class SetbackSectorConstraints
{
    private const int DirectionCount = 16;
    private const int SubdivisionLevels = 1;

    internal static SetbackSectorRows? CreatePlanarRows(ReadOnlySpan<SetbackAffinePatch> patches, Vector3d axis,
        ReadOnlySpan<double> singularAngles, ReadOnlySpan<double> particular, DenseMatrix freeDirections,
        out int? foldedPatch, int subdivisionDepth = SetbackPatchConvexity.GraphSubdivisionDepth)
    {
        if (patches.Length != singularAngles.Length)
            throw new ArgumentException("Each patch needs its singular direction or a negative value.", nameof(singularAngles));
        var prepared = new SetbackSectorPatch[patches.Length];
        for (var i = 0; i < patches.Length; i++)
        {
            var patch = patches[i];
            var curvature = SetbackPatchConvexity.ReadAffineCurvature(patch, axis);
            var side = SetbackPatchConvexity.ReadOrientation(curvature.Base.Orientation, subdivisionDepth);
            if (side == 0)
            {
                foldedPatch = i;
                return null;
            }
            var indices = Array.ConvertAll(patch.Heights, height => height.Variable);
            var pieces = Prepare(indices, [curvature.Base.L, curvature.Base.M, curvature.Base.N], curvature.HeightTerms,
                singularAngles[i], particular, freeDirections);
            prepared[i] = new(pieces, side, 1e-12 * pieces.Scale);
        }
        foldedPatch = null;
        return SetbackSectorRows.Create(freeDirections.RowCount, prepared);
    }

    // Substitute the particular solution and null-space directions before splitting.
    // Planar and curved fills can use the same pieces with different inward margins.
    internal static SetbackSectorPieces Prepare(ReadOnlySpan<int> indices, ReadOnlySpan<BernsteinTensor> fixedTerms,
        BernsteinTensor[][] heightTerms, double singularAngle, ReadOnlySpan<double> particular, DenseMatrix freeDirections)
    {
        if (fixedTerms.Length != 3 || heightTerms.Length != 3 || freeDirections.ColumnCount != particular.Length)
            throw new ArgumentException("The curvature and substitution dimensions must agree.");
        var free = freeDirections.RowCount;
        var angles = new double[DirectionCount + (singularAngle >= 0 ? 2 : 1)];
        for (var i = 0; i < DirectionCount; i++)
            angles[i] = Math.PI * i / DirectionCount;
        if (angles.Length == DirectionCount + 2)
        {
            angles[DirectionCount] = singularAngle;
            Array.Sort(angles, 0, angles.Length - 1);
        }
        angles[^1] = angles[0] + Math.PI;

        var u = 0;
        var v = 0;
        foreach (var tensor in fixedTerms)
        {
            u = Math.Max(u, tensor.DegreeU);
            v = Math.Max(v, tensor.DegreeV);
        }
        var count = checked((u + 1) * (v + 1));
        var fixedPieces = new BernsteinTensor[3][];
        var freePieces = new BernsteinTensor[checked(3 * free)][];
        var scale = 0d;
        for (var k = 0; k < fixedPieces.Length; k++)
        {
            var constant = fixedTerms[k].CopyElevated(u, v);
            var directions = new double[free][];
            for (var f = 0; f < free; f++)
                directions[f] = new double[count];
            var shares = heightTerms[k];
            if (shares.Length != indices.Length)
                throw new ArgumentException("Each height variable needs one share per curvature component.", nameof(heightTerms));
            for (var t = 0; t < indices.Length; t++)
            {
                var variable = indices[t];
                var share = shares[t].CopyElevated(u, v);
                foreach (var value in share)
                    scale = Math.Max(scale, Math.Abs(value));
                AddScaled(constant, particular[variable], share);
                for (var f = 0; f < free; f++)
                {
                    var factor = freeDirections[f, variable];
                    if (factor != 0)
                        AddScaled(directions[f], factor, share);
                }
            }
            scale = Math.Max(scale, fixedTerms[k].MaximumMagnitude());
            fixedPieces[k] = new BernsteinTensor(u, v, constant).Subdivide(SubdivisionLevels);
            for (var f = 0; f < free; f++)
                freePieces[k * free + f] = new BernsteinTensor(u, v, directions[f]).Subdivide(SubdivisionLevels);
        }
        return new(angles, scale, fixedPieces, freePieces);

        static void AddScaled(Span<double> target, double factor, ReadOnlySpan<double> share)
        {
            for (var i = 0; i < target.Length; i++)
                target[i] += factor * share[i];
        }
    }
}
