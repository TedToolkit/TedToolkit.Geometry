// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the graph's shifted curvature matrices and rounding in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

internal readonly record struct SetbackCurvedRounding(double Factor, double WorldDistance, bool Margin)
{
    internal static SetbackCurvedRounding Plain => new(1, 0, false);

    internal double Slack(double scale) => (Margin ? .5e-12 : 1e-12) * Factor * scale;

    internal bool IsNonnegative(BernsteinTensor tensor) =>
        tensor.CheckNonnegative(Slack(tensor.MaximumMagnitude()), SetbackPatchConvexity.GraphSubdivisionDepth) ==
        BernsteinSign.Nonnegative;

    internal int ReadOrientation(BernsteinTensor tensor)
    {
        if (IsNonnegative(tensor))
            return 1;
        return IsNonnegative(tensor.Scale(-1)) ? -1 : 0;
    }
}

internal static partial class SetbackCurvedCurvature
{
    internal static SetbackAffineCurvatures ReadGraphCurvature(SetbackAffinePatch patch, Vector3d axis, double minimum)
    {
        var affine = SetbackPatchConvexity.ReadAffineCurvature(patch, axis);
        if (minimum == 0)
            return affine;

        var products = new BernsteinTensor.Products();
        var (shifted, weight) = ShiftGraphCurvature(patch.Base, affine.Base, axis, minimum, products);
        var scaledWeight = products.Scale(weight);
        var heights = new BernsteinTensor[3][];
        for (var i = 0; i < heights.Length; i++)
            heights[i] = Array.ConvertAll(affine.HeightTerms[i], term => products.Multiply(scaledWeight, products.Scale(term)));
        return new(shifted, heights);
    }

    internal static bool CertifyGraphPatch(SetbackBezierNet net, Vector3d axis, double minimum, SetbackCurvedRounding rounding,
        SetbackFace? first = null, SetbackFace? second = null)
    {
        var curvature = SetbackPatchConvexity.ReadCurvature(net, axis);
        var orientation = rounding.ReadOrientation(curvature.Orientation);
        if (orientation == 0)
            return false;
        if (minimum < 0 && first is not null && second is not null)
            return Certify(net, first, second, axis, minimum, rounding) == BernsteinSign.Nonnegative;

        var products = new BernsteinTensor.Products();
        if (minimum < 0)
            (curvature, _) = ShiftGraphCurvature(net, curvature, axis, minimum, products);
        if (!rounding.IsNonnegative(curvature.L.Scale(orientation)) || !rounding.IsNonnegative(curvature.N.Scale(orientation)))
            return false;
        return rounding.IsNonnegative(ReadDeterminant([curvature.L, curvature.M, curvature.N], products));
    }

    private static (SetbackCurvatureNumerators Curvature, BernsteinTensor Weight) ShiftGraphCurvature(SetbackBezierNet net,
        SetbackCurvatureNumerators original, Vector3d axis, double minimum, BernsteinTensor.Products products)
    {
        var h = net.ReadHomogeneousCoordinates();
        var height = h[0].Scale(axis.X).AddScaled(axis.Y, h[1]).AddScaled(axis.Z, h[2]);
        h[0] = h[0].AddScaled(-axis.X, height);
        h[1] = h[1].AddScaled(-axis.Y, height);
        h[2] = h[2].AddScaled(-axis.Z, height);
        var w3 = products.Multiply(products.Multiply(h[3], h[3]), h[3]);
        var metric = ReadFirstForm(h, products);
        return (new(Shift(original.L, metric[0]), Shift(original.M, metric[1]), Shift(original.N, metric[2]),
            original.Orientation), w3);

        BernsteinTensor Shift(BernsteinTensor entry, BernsteinTensor form) =>
            products.Multiply(w3, entry).AddScaled(-minimum, products.Multiply(original.Orientation, form));
    }
}
