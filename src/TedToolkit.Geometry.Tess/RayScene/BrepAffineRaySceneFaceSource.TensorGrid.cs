// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Axis::spans and Grid::insert in solidcore-kernel/src/eval/ray_spline.rs.

namespace TedToolkit.Geometry.Tess;

internal sealed partial class BrepAffineRaySceneFaceSource
{
    private readonly record struct TensorControl(EnclosedPoint Numerator, I Weight)
    {
        internal TensorControl Blend(TensorControl other, I fraction) =>
            new(new(Numerator.X.Blend(other.Numerator.X, fraction), Numerator.Y.Blend(other.Numerator.Y, fraction),
                Numerator.Z.Blend(other.Numerator.Z, fraction)), Weight.Blend(other.Weight, fraction));

        // Knot insertion uses the full interval ratio. Intersect each component with the
        // convex hull so equal coordinates and unit weights remain exact.
        internal TensorControl Interpolate(TensorControl next, I alpha)
        {
            var beta = I.Point(1) - alpha;
            return new(new(Mix(Numerator.X, next.Numerator.X), Mix(Numerator.Y, next.Numerator.Y),
                Mix(Numerator.Z, next.Numerator.Z)), Mix(Weight, next.Weight));

            I Mix(I before, I after)
            {
                var hull = before.Hull(after);
                return (before * beta + after * alpha).Intersect(hull) ?? hull;
            }
        }
    }

    // Private to one preparation. Only the finished U-fast net is published to the scene cache.
    private sealed class TensorGrid(TensorControl[] controls, int stride)
    {
        internal TensorControl[] Controls { get; private set; } = controls;
        internal int Stride { get; private set; } = stride;

        internal BrepRayFaceStatus ReadSpans(ReadOnlySpan<double> source, int degree, double start, double end,
            bool alongU, ref ulong work, out TensorSpan[] spans)
        {
            spans = [];
            if (!(source[0] <= start && start < end && end <= source[^1]))
                return BrepRayFaceStatus.Refused;
            if (!BrepRaySceneWork.TrySpend(ref work, (ulong)source.Length))
                return BrepRayFaceStatus.WorkExhausted;

            // Walk each distinct retained boundary, including exact chart endpoints inside a span.
            // Keep the source unchanged while the insertion index advances in the expanded knots.
            var knots = new List<double>(source.Length);
            knots.AddRange(source);
            var span = degree;
            var previous = double.NegativeInfinity;
            foreach (var knot in source)
            {
                var value = Math.Clamp(knot, start, end);
                if (value == previous || value == source[0] || value == source[^1])
                    continue;
                previous = value;
                while (knots[span + 1] <= value)
                    span++;
                var multiplicity = 0;
                while (knots[span - multiplicity] == value)
                    multiplicity++;
                for (; multiplicity < degree; multiplicity++)
                {
                    var status = Insert(knots, span, degree, value, alongU, ref work);
                    if (status != BrepRayFaceStatus.Qualified)
                        return status;
                    span++;
                }
            }

            if (!BrepRaySceneWork.TrySpend(ref work, (ulong)knots.Count))
                return BrepRayFaceStatus.WorkExhausted;
            var result = new List<TensorSpan>();
            for (var i = degree; i < knots.Count - degree - 1; i++)
            {
                var lo = knots[i];
                var hi = knots[i + 1];
                if (lo < start || hi > end || !(lo < hi))
                    continue;
                if (result.Count == MaximumTensorSpans || lo != (result.Count == 0 ? start : result[^1].High))
                    return BrepRayFaceStatus.Refused;
                result.Add(new(i - degree, lo, hi));
            }
            if (result.Count == 0 || result[^1].High != end)
                return BrepRayFaceStatus.Refused;
            spans = result.ToArray();
            return BrepRayFaceStatus.Qualified;
        }

        private BrepRayFaceStatus Insert(List<double> knots, int span, int degree, double knot, bool alongU, ref ulong work)
        {
            var width = Stride + (alongU ? 1 : 0);
            var height = Controls.Length / Stride + (alongU ? 0 : 1);
            var count = width * height;
            if (count > MaximumTensorControls || knots.Count >= MaximumTensorKnots)
                return BrepRayFaceStatus.Refused;
            if (!BrepRaySceneWork.TrySpend(ref work, (ulong)(12 * count + knots.Count)))
                return BrepRayFaceStatus.WorkExhausted;

            var first = span + 1 - degree;
            Span<I> ratios = stackalloc I[MaximumTensorDegree];
            for (var i = first; i <= span; i++)
            {
                var lo = knots[i];
                var hi = knots[i + degree];
                if (!(lo <= knot && knot <= hi && lo < hi))
                    return BrepRayFaceStatus.Refused;
                if (knot == lo || knot == hi)
                    ratios[i - first] = I.Point(knot == hi ? 1 : 0);
                else
                {
                    var ratio = (I.Point(knot) - I.Point(lo)) / (I.Point(hi) - I.Point(lo));
                    if (ratio.Intersect(I.Unit) is not { } enclosed)
                        return BrepRayFaceStatus.Refused;
                    ratios[i - first] = enclosed;
                }
            }

            var refined = new TensorControl[count];
            var step = alongU ? 1 : Stride;
            for (var v = 0; v < height; v++)
            for (var u = 0; u < width; u++)
            {
                var i = alongU ? u : v;
                var at = v * Stride + u;
                refined[v * width + u] = i < first ? Controls[at] :
                    i > span ? Controls[at - step] :
                    Controls[at - step].Interpolate(Controls[at], ratios[i - first]);
            }
            knots.Insert(span + 1, knot);
            Controls = refined;
            Stride = width;
            return BrepRayFaceStatus.Qualified;
        }
    }
}
