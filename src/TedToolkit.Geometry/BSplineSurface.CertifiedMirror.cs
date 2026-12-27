// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Local::mirrored_by, Local::mirrored and mirror in surface/extend.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int MaximumMirrorSteps = 4096;

    private (BSplineSurface? Surface, double Error, bool WeightLimited) BuildCertifiedMirror(bool alongU,
        bool atStart, double target, bool curvature)
    {
        var knots = new List<double>(alongU ? _knotsU : _knotsV);
        var degree = alongU ? DegreeU : DegreeV;
        var originalCount = knots.Count - degree - 1;
        if (atStart)
        {
            knots.Reverse();
            for (var i = 0; i < knots.Count; i++)
                knots[i] = -knots[i];
            target = -target;
        }

        var rows = new List<RoundedSplineControl>[alongU ? ControlPointCountV : ControlPointCountU];
        for (var row = 0; row < rows.Length; row++)
        {
            var origin = ReadStoredSurfaceControl(alongU, atStart, row, 0).Point;
            var line = new List<RoundedSplineControl>(originalCount);
            for (var depth = originalCount - 1; depth >= 0; depth--)
            {
                var (point, weight) = ReadStoredSurfaceControl(alongU, atStart, row, depth);
                line.Add(Control(Difference(point, origin) * weight, weight));
            }
            rows[row] = line;
        }

        for (var step = 0; knots[^1] < target; step++)
        {
            if (step >= MaximumMirrorSteps)
                return default;
            var start = knots[degree];
            var end = knots[^1];
            var inside = knots[^(degree + 2)];
            var reach = Math.Min(target - end, end - (curvature ? inside : start));
            var gap = RequiredKnotGap(knots[0], target);
            var cut = SnapMirrorCut(knots, Math.Max(start, end - reach), end, gap);
            var next = end + (end - cut);
            if (Math.Abs(next - target) < gap && Math.Abs(next - target) <= Math.Abs(end) * (double.BitIncrement(1d) - 1) * 2)
                next = target;

            // Split before a short remainder would place the new endpoint within the
            // separation required by the knot vector.
            if (0 < target - next && target - next < gap)
            {
                cut = SnapMirrorCut(knots, Math.Max(start, end - (target - end - 2 * gap)), end, gap);
                next = end + (end - cut);
            }
            if (!double.IsFinite(next) || next - end < gap || cut < start || cut >= end ||
                (0 < target - next && target - next < gap))
                return default;

            var inner = knots.Where(knot => cut < knot && knot < end).Reverse()
                .Select(knot => end + (end - knot)).ToArray();
            var first = inner.Length == 0 ? next : inner[0];
            var second = inner.Length < 2 ? next : inner[1];
            var h1 = ((Interval)end).TightSubtract(inside);
            var h2 = ((Interval)end).TightSubtract(knots[^(degree + 3)]);
            var g1 = ((Interval)first).TightSubtract(end);
            var g2 = ((Interval)second).TightSubtract(end);
            foreach (var row in rows)
            {
                var piece = ClipMirrorPiece(row, knots, degree, cut, inner.Length + degree + 1);
                if (!AppendMirrorPiece(row, piece, curvature && degree >= 2, h1, h2, g1, g2))
                    return default;
            }
            knots.RemoveAt(knots.Count - 1);
            knots.AddRange(inner);
            for (var i = 0; i <= degree; i++)
                knots.Add(next);
            if (target - next < gap)
                break;
        }

        var added = rows[0].Count - originalCount;
        if (added <= 0 || !KeepsDistinctKnots(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(knots),
                RequiredKnotGap(knots[0], knots[^1])))
            return default;
        if (atStart)
        {
            knots.Reverse();
            for (var i = 0; i < knots.Count; i++)
                knots[i] = -knots[i];
        }
        return StoreCertifiedContinuation(alongU, atStart, knots.ToArray(), added,
            (row, _, _) => rows[row].GetRange(originalCount, added).ToArray());
    }

    private static double SnapMirrorCut(List<double> knots, double cut, double end, double gap)
    {
        var index = knots.BinarySearch(cut);
        if (index >= 0)
            return cut;
        index = ~index;
        var below = index == 0 ? double.NegativeInfinity : knots[index - 1];
        var above = knots[index] == end ? double.PositiveInfinity : knots[index];
        var nearest = cut - below <= above - cut ? below : above;
        return Math.Abs(nearest - cut) < gap ? nearest : cut;
    }

    private static RoundedSplineControl[] ClipMirrorPiece(List<RoundedSplineControl> row, List<double> expansion,
        int degree, double cut, int length)
    {
        var first = expansion.FindIndex(knot => knot >= cut);
        var after = expansion.FindIndex(first, knot => knot > cut);
        var refine = degree - (after - first);
        if (refine <= 0)
            return row.GetRange(row.Count - length, length).ToArray();

        // Refine to multiplicity p in a copy. Controls outside the chosen tail
        // are used for the knot blends but are never replaced in the source.
        var knots = new List<double>(expansion);
        var controls = new List<RoundedSplineControl>(row);
        for (var i = 0; i < refine; i++)
        {
            var span = after - 1 + i;
            var multiplicity = after - first + i;
            var last = span - multiplicity;
            controls.Insert(last + 1, controls[last]);
            for (var j = last; j > span - degree; j--)
                controls[j] = RoundedSplineControl.Blend(controls[j - 1], controls[j], cut, knots[j], knots[j + degree]);
            knots.Insert(span + 1, cut);
        }
        return controls.GetRange(controls.Count - length, length).ToArray();
    }

    private static bool AppendMirrorPiece(List<RoundedSplineControl> row, RoundedSplineControl[] piece, bool curvature,
        Interval h1, Interval h2, Interval g1, Interval g2)
    {
        var end = row[^1];
        var previous = row[^2];
        var leg = SubtractMirrorControl(end, previous);
        var direction = MirrorNumerator(end) * previous.Weight - MirrorNumerator(previous) * end.Weight;
        var squared = direction.LengthSquared();
        // surface/extend.rs::mirror uses a point reflection when the computed
        // squared leg vanishes. Check the largest enclosed coordinate before
        // outward rounding adds a subnormal to each square. A lower bound of
        // zero alone cannot distinguish underflow from an unresolved direction.
        var largest = Math.Max(direction.X.Magnitude, Math.Max(direction.Y.Magnitude, direction.Z.Magnitude));
        var pointReflection = largest * largest == 0;
        // A one-span quadratic curvature piece needs only the direct tangent
        // control and the C2 solve. Require a resolved normal only for controls
        // that actually divide by the squared leg in the reflection below.
        if (piece.Length > (curvature ? 3 : 2) && !pointReflection && !(squared.Low > 0 && squared.IsFinite))
            return false;
        var h = MirrorNumerator(end);
        var first = SubtractMirrorControl(ScaleMirrorControl(end, 2), piece[^2]);
        var second = default(RoundedSplineControl);
        if (curvature)
        {
            var change = SubtractMirrorControl(ScaleMirrorControl(leg, 1 / h1),
                ScaleMirrorControl(SubtractMirrorControl(previous, row[^3]), 1 / h2));
            var derivative = RoundedSplineControl.Add(ScaleMirrorControl(change, g1 / h1),
                ScaleMirrorControl(SubtractMirrorControl(first, end), 1 / g1));
            second = RoundedSplineControl.Add(first, ScaleMirrorControl(derivative, g2));
        }
        row.Add(first);
        for (var i = 2; i < piece.Length; i++)
        {
            var point = piece[^(i + 1)];
            if (i == 2 && curvature)
                row.Add(second);
            else if (pointReflection)
                row.Add(SubtractMirrorControl(ScaleMirrorControl(end, 2), point));
            else
            {
                var offset = MirrorNumerator(point) * end.Weight - h * point.Weight;
                var dot = direction.X * offset.X + direction.Y * offset.Y + direction.Z * offset.Z;
                // The projection can be finite even when the squared leg is a
                // positive subnormal whose reciprocal overflows. Divide the
                // interval endpoints directly after the positive lower check.
                var factor = (2 * dot).TightDivide(squared);
                row.Add(SubtractMirrorControl(point, ScaleMirrorControl(leg, factor)));
            }
        }
        return true;
    }

    private static RoundedVector3d MirrorNumerator(RoundedSplineControl point) => new(point.X, point.Y, point.Z);

    private static RoundedSplineControl SubtractMirrorControl(RoundedSplineControl a, RoundedSplineControl b) =>
        new(a.X.TightSubtract(b.X), a.Y.TightSubtract(b.Y), a.Z.TightSubtract(b.Z), a.Weight.TightSubtract(b.Weight));

    private static RoundedSplineControl ScaleMirrorControl(RoundedSplineControl a, Interval factor) =>
        new(a.X.TightMultiply(factor), a.Y.TightMultiply(factor), a.Z.TightMultiply(factor), a.Weight.TightMultiply(factor));
}
