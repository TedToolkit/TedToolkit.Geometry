// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar containment and plane_bound in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal static class SetbackPlanarContainment
{
    internal static double ReadKeptBound(BSplineSurface[] patches, SetbackSupportPlane[] orderedPlanes, double tolerance)
    {
        var count = orderedPlanes.Length;
        if (count < 3 || patches.Length != 2L * count)
            throw new ArgumentException("The fill needs one setback patch and one interior patch per support plane.", nameof(patches));
        var convex = new bool[count];
        for (var i = 0; i < count; i++)
        {
            var plane = orderedPlanes[i];
            convex[i] = patches[i].Evaluate(0, .5).OffsetFrom(plane.Point).Dot(plane.Normal) < 0;
        }
        if (Array.TrueForAll(convex, sign => sign == convex[0]))
            return ReadBound(patches, orderedPlanes, convex[0], tolerance);

        var vertex = SetbackGraphBoundary.ReadOrigin(orderedPlanes);
        var nets = Array.ConvertAll(patches, SetbackBezierNet.FromSurface);
        var worst = double.NegativeInfinity;
        for (var i = 0; i < count; i++)
        {
            var previous = (i + count - 1) % count;
            if (convex[previous] == convex[i])
                worst = Math.Max(worst, ReadBound(patches, orderedPlanes.AsSpan(i, 1), convex[i], tolerance));
            else if (SetbackKeptFaceCertificate.IsClear(patches, nets, i, orderedPlanes[i].Normal, vertex, tolerance))
                worst = Math.Max(worst, 0);
            else
                return double.PositiveInfinity;
        }
        return worst;
    }

    internal static double ReadBound(ReadOnlySpan<BSplineSurface> patches, ReadOnlySpan<SetbackSupportPlane> planes,
        bool convex, double tolerance)
    {
        if (patches.IsEmpty)
            throw new ArgumentException("A containment certificate requires at least one patch.", nameof(patches));
        var side = convex ? 1d : -1d;
        var worst = double.NegativeInfinity;
        foreach (var patch in patches)
        foreach (var plane in planes)
        {
            var normal = plane.Normal.Scale(side);
            var hull = double.NegativeInfinity;
            foreach (var point in patch.ControlPoints)
                hull = Math.Max(hull, point.OffsetFrom(plane.Point).Dot(normal));
            if (hull > tolerance && patch.ControlPointCountU == patch.DegreeU + 1 && patch.ControlPointCountV == patch.DegreeV + 1)
                hull = ReadPatchBound(patch, plane.Point, normal, tolerance);
            worst = Math.Max(worst, hull);
        }
        return worst;
    }

    private static double ReadPatchBound(BSplineSurface patch, Point3d origin, Vector3d normal, double tolerance)
    {
        const int depth = SetbackPatchConvexity.GraphSubdivisionDepth;
        var (u, v) = (patch.DegreeU, patch.DegreeV);
        var controls = patch.ControlPoints;
        var numerator = new double[controls.Length];
        var weights = new double[controls.Length];
        var inputWeights = patch.Weights;
        var minWeight = double.PositiveInfinity;
        var size = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var w = inputWeights.IsEmpty ? 1d : inputWeights[i];
            var delta = controls[i].OffsetFrom(origin);
            var terms = Math.Abs(delta.X * normal.X) + Math.Abs(delta.Y * normal.Y) + Math.Abs(delta.Z * normal.Z);
            size = Math.Max(size, w * terms);
            minWeight = Math.Min(minWeight, w);
            weights[i] = w;
            numerator[i] = w * delta.Dot(normal);
        }
        var operations = 8d + depth * (u + v);
        var shrink = 1 - SetbackBoundaryClearance.RoundingFactor(operations);
        if (!(minWeight > 0 && shrink > 0))
            return double.PositiveInfinity;
        var roundoff = 3 * SetbackBoundaryClearance.RoundingFactor(operations + 2) * size / (minWeight * shrink);
        return SubdivideBound(new(u, v, numerator), new(u, v, weights), tolerance - roundoff, depth) + roundoff;
    }

    private static double SubdivideBound(BernsteinTensor numerator, BernsteinTensor denominator, double limit, int depth)
    {
        var values = numerator.Controls;
        var weights = denominator.Controls;
        var hull = double.NegativeInfinity;
        for (var i = 0; i < values.Length; i++)
        {
            if (!(weights[i] > 0))
                return double.PositiveInfinity;
            hull = Math.Max(hull, values[i] / weights[i]);
        }
        if (hull <= limit || depth == 0 || !double.IsFinite(hull))
            return hull;
        var numerators = numerator.SplitFour();
        var denominators = denominator.SplitFour();
        var worst = double.NegativeInfinity;
        for (var i = 0; i < numerators.Length; i++)
            worst = Math.Max(worst, SubdivideBound(numerators[i], denominators[i], limit, depth - 1));
        return worst;
    }
}
