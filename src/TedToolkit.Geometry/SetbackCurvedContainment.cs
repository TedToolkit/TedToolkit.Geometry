// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts containment_curved in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

internal static class SetbackCurvedContainment
{
    internal static double ReadBound(ReadOnlySpan<BSplineSurface> patches, ReadOnlySpan<SetbackFace> supports,
        ReadOnlySpan<int> cycleFaces, bool convex)
    {
        if (patches.IsEmpty || supports.IsEmpty || cycleFaces.Length > patches.Length)
            throw new ArgumentException("A curved containment certificate needs patches and their support faces.");
        foreach (var index in cycleFaces)
            if ((uint)index >= supports.Length)
                throw new ArgumentOutOfRangeException(nameof(cycleFaces));

        var products = new BernsteinTensor.Products();
        for (var i = 0; i < patches.Length; i++)
        {
            var patch = patches[i];
            if (patch.ControlPointCountU != patch.DegreeU + 1 || patch.ControlPointCountV != patch.DegreeV + 1)
                throw new ArgumentException("Curved containment requires single-span patches.", nameof(patches));

            var weights = patch.Weights.IsEmpty ? new double[patch.ControlPoints.Length] : patch.Weights.ToArray();
            if (patch.Weights.IsEmpty)
                Array.Fill(weights, 1);
            var w = new BernsteinTensor(patch.DegreeU, patch.DegreeV, weights);
            for (var faceIndex = 0; faceIndex < supports.Length; faceIndex++)
            {
                var (form, scale) = ReadForm(patch, w, supports[faceIndex], convex, products);
                if (i < cycleFaces.Length)
                {
                    var start = cycleFaces[i] == faceIndex;
                    var end = cycleFaces[(i + 1) % cycleFaces.Length] == faceIndex;
                    if (start || end)
                    {
                        var factor = FactorBoundary(form, atEnd: !start, out var dropped);
                        if (!(dropped <= 1e-11 * scale))
                            return double.PositiveInfinity;
                        form = factor;
                    }
                }
                if (form.CheckNonnegative(1e-12 * scale, SetbackPatchConvexity.GraphSubdivisionDepth) != BernsteinSign.Nonnegative)
                    return double.PositiveInfinity;
            }
        }
        return 0;
    }

    private static (BernsteinTensor Form, double Scale) ReadForm(BSplineSurface patch, BernsteinTensor w, SetbackFace support,
        bool convex, BernsteinTensor.Products products)
    {
        var side = convex ? -1d : 1d;
        if (support.Surface is PlanarSurface3d plane)
        {
            var u = ReadOffset(patch, w, plane.Origin);
            var n = support.OutwardNormal;
            var bound = Math.Abs(n.X) * u[0].MaximumMagnitude() + Math.Abs(n.Y) * u[1].MaximumMagnitude() +
                Math.Abs(n.Z) * u[2].MaximumMagnitude();
            return (Dot(u, n).Scale(side), bound);
        }

        BernsteinTensor[] radial;
        BernsteinTensor radius;
        if (support.Surface is SphereSurface3d sphere)
        {
            radial = ReadOffset(patch, w, sphere.Frame.Origin);
            radius = w.Scale(sphere.Radius);
        }
        else
        {
            var (frame, baseRadius, slope) = support.Surface switch
            {
                CylinderSurface3d cylinder => (cylinder.Frame, cylinder.Radius, 0d),
                ConeSurface3d cone => (cone.Frame, cone.RadiusAtOrigin, cone.Slope),
                _ => throw new ArgumentException("Unsupported curved containment surface.", nameof(support)),
            };
            var u = ReadOffset(patch, w, frame.Origin);
            var axis = frame.ZAxis;
            var height = Dot(u, axis);
            radial = [u[0].AddScaled(-axis.X, height), u[1].AddScaled(-axis.Y, height), u[2].AddScaled(-axis.Z, height)];
            radius = w.Scale(baseRadius).AddScaled(slope, height);
        }
        var distanceSquared = products.Multiply(radial[0], radial[0]).AddScaled(1, products.Multiply(radial[1], radial[1]))
            .AddScaled(1, products.Multiply(radial[2], radial[2]));
        var radiusSquared = products.Multiply(radius, radius);
        return (distanceSquared.AddScaled(-1, radiusSquared).Scale(support.OrientOffset(side)),
            distanceSquared.MaximumMagnitude() + radiusSquared.MaximumMagnitude());
    }

    private static BernsteinTensor[] ReadOffset(BSplineSurface patch, BernsteinTensor w, Point3d origin)
    {
        var points = patch.ControlPoints;
        var weights = w.Controls;
        double[][] values = [new double[points.Length], new double[points.Length], new double[points.Length]];
        for (var i = 0; i < points.Length; i++)
        {
            var delta = points[i].OffsetFrom(origin);
            values[0][i] = weights[i] * delta.X;
            values[1][i] = weights[i] * delta.Y;
            values[2][i] = weights[i] * delta.Z;
        }
        return Array.ConvertAll(values, component => new BernsteinTensor(patch.DegreeU, patch.DegreeV, component));
    }

    private static BernsteinTensor Dot(BernsteinTensor[] direction, Vector3d vector) =>
        direction[0].Scale(vector.X).AddScaled(vector.Y, direction[1]).AddScaled(vector.Z, direction[2]);

    private static BernsteinTensor FactorBoundary(BernsteinTensor form, bool atEnd, out double dropped)
    {
        var q = form.DegreeV;
        if (q < 2)
            throw new ArgumentException("A patch's implicit form at a contact side needs degree at least two.", nameof(form));
        var quotient = new double[(form.DegreeU + 1) * (q - 1)];
        dropped = 0;
        for (var u = 0; u <= form.DegreeU; u++)
        for (var v = 0; v <= q; v++)
        {
            var distance = atEnd ? q - v : v;
            var coefficient = form[u, v];
            if (distance < 2)
            {
                dropped = Math.Max(dropped, Math.Abs(coefficient));
                continue;
            }
            // Dividing by v² or (1 - v)² changes the Bernstein degree
            // and rescales the remaining coefficients by the binomial ratio.
            var column = atEnd ? v : v - 2;
            quotient[u * (q - 1) + column] = coefficient * ((double)q * (q - 1) / ((double)distance * (distance - 1)));
        }
        return new(form.DegreeU, q - 2, quotient);
    }
}
