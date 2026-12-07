// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Local::ruled_product and the Bernstein products in surface/extend.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // SolidCore admits product degrees through its degree-17 spline limit.
    private const int MaximumRuledProductInputDegree = 8;

    private RuledProduct? PrepareRuledProduct(bool alongU, bool atStart, double boundary, double firstInside)
    {
        var transverseDegree = alongU ? DegreeV : DegreeU;
        if (_weights.Length == 0 || transverseDegree > MaximumRuledProductInputDegree)
            return null;
        var across = alongU ? _knotsV : _knotsU;
        var axial = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var alongCount = axial.Length - degree - 1;
        var acrossCount = across.Length - transverseDegree - 1;
        if (across[0] != across[transverseDegree] || across[^1] != across[acrossCount] ||
            across[transverseDegree + 1] == across[0] || across[acrossCount - 1] == across[^1] ||
            !KeepsDistinctKnots(across, RequiredKnotGap(across[0], across[^1])))
            return null;

        var lowest = double.PositiveInfinity;
        var highest = 0d;
        for (var row = 0; row < acrossCount; row++)
        {
            var end = ReadStoredSurfaceControl(alongU, atStart, row, 0).Weight;
            var previous = ReadStoredSurfaceControl(alongU, atStart, row, 1).Weight;
            var ratio = ((Interval)previous).TightDivide(end);
            lowest = Math.Min(lowest, ratio.High);
            highest = Math.Max(highest, ratio.Low);
        }
        if (!(highest - lowest > 4.440892098500629e-16 * highest))
            return null;

        var productDegree = 2 * transverseDegree;
        var transverseKnots = new List<double>(across.Length * 2);
        var spans = new List<int>();
        for (var i = transverseDegree; i < acrossCount; i++)
        {
            if (across[i] == across[i + 1])
                continue;
            if (spans.Count != 0 && i - spans[^1] > transverseDegree)
                return null;
            var repeats = spans.Count == 0 ? productDegree + 1 : productDegree;
            for (var j = 0; j < repeats; j++)
                transverseKnots.Add(across[i]);
            spans.Add(i);
        }
        for (var i = 0; i <= productDegree; i++)
            transverseKnots.Add(across[^1]);
        var columns = spans.Count * productDegree + 1;
        var source = new RoundedSplineControl[SurfaceExtensionGridSize(alongCount, columns)];
        var direction = new RoundedVector3d[columns];
        var origin = ReadStoredSurfaceControl(alongU, atStart, 0, 0).Point;
        var joint = atStart ? 0 : alongCount - 1;
        var back = atStart ? 1 : joint - 1;

        for (var piece = 0; piece < spans.Count; piece++)
        {
            var span = spans[piece];
            var first = span - transverseDegree;
            var width = transverseDegree + 1;
            var controls = new RoundedSplineControl[SurfaceExtensionGridSize(alongCount, width)];
            for (var u = 0; u < alongCount; u++)
            for (var v = 0; v < width; v++)
            {
                var depth = atStart ? u : alongCount - 1 - u;
                var (point, weight) = ReadStoredSurfaceControl(alongU, atStart, first + v, depth);
                controls[u * width + v] = Control(Difference(point, origin) * weight, weight);
            }
            var bezier = ExtractAxis(controls, alongCount, width, first, across, across[span], across[span + 1],
                alongU: false);
            var end = bezier.AsSpan(joint * width, width);
            var previous = bezier.AsSpan(back * width, width);
            for (var k = piece == 0 ? 0 : 1; k <= productDegree; k++)
            {
                var column = piece * productDegree + k;
                var firstTerm = Math.Max(0, k - transverseDegree);
                var lastTerm = Math.Min(k, transverseDegree);
                for (var i = firstTerm; i <= lastTerm; i++)
                {
                    var j = k - i;
                    var coefficient = ((Interval)(ChooseProduct(transverseDegree, i) * ChooseProduct(transverseDegree, j)))
                        .TightDivide(ChooseProduct(productDegree, k));
                    var factor = coefficient.TightMultiply(end[j].Weight);
                    for (var u = 0; u < alongCount; u++)
                    {
                        var index = u * columns + column;
                        var term = RoundedSplineControl.Scale(bezier[u * width + i], factor);
                        source[index] = RoundedSplineControl.Add(source[index], term);
                    }
                    // In H_u W - H W_u the two copies of H W cancel. This
                    // difference uses the preceding column directly.
                    var numerator = new RoundedVector3d(end[i].X, end[i].Y, end[i].Z);
                    var prior = new RoundedVector3d(previous[i].X, previous[i].Y, previous[i].Z);
                    direction[column] += numerator * coefficient.TightMultiply(previous[j].Weight) - prior * factor;
                }
            }
        }
        return new(alongU, atStart, degree, productDegree, axial, transverseKnots.ToArray(), source, direction,
            origin, boundary, firstInside);
    }

    private static int ChooseProduct(int n, int k)
    {
        var value = 1;
        for (var i = 1; i <= k; i++)
            value = value * (n + 1 - i) / i;
        return value;
    }

    private sealed class RuledProduct(bool alongU, bool atStart, int degree, int transverseDegree, double[] axial,
        double[] across, RoundedSplineControl[] source, RoundedVector3d[] direction, Point3d origin,
        double boundary, double firstInside)
    {
        public (BSplineSurface? Surface, double Error, bool WeightLimited, double SourceError) Build(double target)
        {
            var knots = new double[checked(axial.Length + degree)];
            axial.AsSpan(atStart ? 1 : 0, axial.Length - 1).CopyTo(knots.AsSpan(atStart ? degree + 1 : 0));
            knots.AsSpan(atStart ? 0 : axial.Length - 1, degree + 1).Fill(target);
            if (!KeepsDistinctKnots(knots, RequiredKnotGap(knots[0], knots[^1])))
                return default;

            var columns = direction.Length;
            var originalCount = axial.Length - degree - 1;
            var totalCount = originalCount + degree;
            var points = new Point3d[SurfaceExtensionGridSize(totalCount, columns)];
            var weights = new double[points.Length];
            var end = atStart ? 0 : originalCount - 1;
            var original = new ProductError();
            var extension = new ProductError();
            var step = ((Interval)target).TightSubtract(boundary).TightDivide(((Interval)boundary).TightSubtract(firstInside));
            for (var u = 0; u < originalCount; u++)
            for (var v = 0; v < columns; v++)
            {
                var control = source[u * columns + v];
                var dst = Index(u + (atStart ? degree : 0), v);
                if (!StoreProductControl(control, origin, out points[dst], out weights[dst], out var error))
                    return default;
                if (u == end)
                    extension.Include(error);
                original.Include(error);
            }

            for (var i = 1; i <= degree; i++)
            for (var j = 0; j < columns; j++)
            {
                var joint = source[end * columns + j];
                var shift = direction[j] * step.TightMultiply(i);
                var continued = new RoundedSplineControl(joint.X.TightAdd(shift.X),
                    joint.Y.TightAdd(shift.Y), joint.Z.TightAdd(shift.Z), joint.Weight);
                var dst = Index(atStart ? degree - i : originalCount + i - 1, j);
                if (!StoreProductControl(continued, origin, out points[dst], out weights[dst], out var error))
                    return default;
                extension.Include(error);
            }
            var sourceError = original.Bound;
            var extensionError = extension.Bound;
            if (!double.IsFinite(sourceError) || !double.IsFinite(extensionError))
                return default;
            var surface = CreateUnclamped(alongU ? degree : transverseDegree, alongU ? transverseDegree : degree,
                points, alongU ? knots : across, alongU ? across : knots, weights);
            return (surface, extensionError, false, sourceError);

            int Index(int u, int v) => alongU ? u * columns + v : v * totalCount + u;
        }
    }

    private static bool StoreProductControl(RoundedSplineControl control, Point3d origin, out Point3d point,
        out double weight, out ProductError error)
    {
        point = default;
        weight = default;
        error = default;
        if (!(control.Weight.Low > 0 && control.Weight.IsFinite))
            return false;
        weight = Midpoint(control.Weight);
        var local = new RoundedVector3d(control.X.TightDivide(control.Weight),
            control.Y.TightDivide(control.Weight), control.Z.TightDivide(control.Weight));
        point = new(Midpoint(local.X.TightAdd(origin.X)), Midpoint(local.Y.TightAdd(origin.Y)),
            Midpoint(local.Z.TightAdd(origin.Z)));
        if (!point.IsFinite || !local.IsFinite)
            return false;
        error = new(ReadNorm(Difference(point, origin) - local).High,
            ((Interval)weight).TightSubtract(control.Weight).Magnitude, ReadNorm(local).High, weight);
        return true;
    }

    private record struct ProductError(double Position, double Weight, double Radius, double MinimumWeight)
    {
        public readonly double Bound => ((Interval)Position + (Interval)2 * Radius * Weight / MinimumWeight).High;

        public void Include(ProductError control)
        {
            Position = Math.Max(Position, control.Position);
            Weight = Math.Max(Weight, control.Weight);
            Radius = Math.Max(Radius, control.Radius);
            MinimumWeight = MinimumWeight == 0 ? control.MinimumWeight : Math.Min(MinimumWeight, control.MinimumWeight);
        }
    }
}
