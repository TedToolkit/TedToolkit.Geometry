// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvElevateDegree and N_BezElevateDegree in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

internal static class SplineDegreeElevation
{
    internal readonly record struct Section(int SourceStart, int SourceLength, int TargetStart, int TargetLength);

    internal static (double[] Knots, List<Section> Sections) Prepare(ReadOnlySpan<double> knots, int degree, int targetDegree)
    {
        var increment = targetDegree - degree;
        var distinct = 1;
        for (var i = 1; i < knots.Length; i++)
            if (knots[i] != knots[i - 1])
                distinct++;

        var knotCount = knots.Length + (long)increment * distinct;
        if (knotCount > Array.MaxLength)
            throw new ArgumentOutOfRangeException(nameof(targetDegree), "The elevated knot vector would be too large.");

        var elevated = new double[(int)knotCount];
        var sections = new List<Section>();
        var inputSection = 0;
        var outputSection = 0;
        var written = 0;
        for (var i = 0; i < knots.Length;)
        {
            var next = i + 1;
            var knot = knots[i];
            while (next < knots.Length && knots[next] == knot)
                next++;

            var multiplicity = next - i;
            var count = multiplicity + increment;
            elevated.AsSpan(written, count).Fill(knot);
            var nextWritten = written + count;

            if (next == knots.Length || (i > 0 && multiplicity == degree + 1))
            {
                // A full block ends this section and starts the next, with independent controls.
                sections.Add(new(inputSection, next - inputSection, outputSection, nextWritten - outputSection));
                inputSection = i;
                outputSection = written;
            }

            written = nextWritten;
            i = next;
        }
        return (elevated, sections);
    }

    internal static void ElevateSection<T>(ReadOnlySpan<double> knots, ReadOnlySpan<T> source, ReadOnlySpan<double> targetKnots,
        Span<T> controls, Span<T> bezier, Span<T> carry, Span<T> elevated)
        where T : struct, ISplineControl<T> =>
        TransformSection<T, T>(knots, source, targetKnots, controls, bezier, carry, elevated, ElevateBezierControl<T>);

    internal delegate TResult BezierControlTransform<TSource, TResult>(ReadOnlySpan<TSource> controls,
        int targetDegree, int row, double spanStart, double spanEnd);

    internal static void TransformSection<TSource, TResult>(ReadOnlySpan<double> knots, ReadOnlySpan<TSource> source,
        ReadOnlySpan<double> targetKnots, Span<TResult> controls, Span<TSource> bezier, Span<TSource> carry,
        Span<TResult> elevated, BezierControlTransform<TSource, TResult> transform)
        where TSource : struct, ISplineControl<TSource>
        where TResult : struct, ISplineControl<TResult>
    {
        var degree = bezier.Length - 1;
        var targetDegree = elevated.Length - 1;
        if (degree == 0)
        {
            controls.Fill(transform(source[..1], 0, 0, knots[0], knots[0]));
            return;
        }
        source[..(degree + 1)].CopyTo(bezier);
        controls[0] = transform(source[..1], 0, 0, knots[0], knots[0]);

        var start = degree;
        var end = degree + 1;
        var deficit = -1;
        var controlIndex = 1;
        var knotIndex = targetDegree + 1;
        while (end < knots.Length - 1)
        {
            var firstCopy = end;
            while (end < knots.Length - 1 && knots[end] == knots[end + 1])
                end++;

            var multiplicity = end - firstCopy + 1;
            var previousDeficit = deficit;
            deficit = degree - multiplicity;
            var firstElevated = previousDeficit > 0 ? (previousDeficit + 2) / 2 : 1;
            var lastElevated = deficit > 0 ? targetDegree - (deficit + 1) / 2 : targetDegree;

            // Isolate the current Bézier span.
            for (var pass = 1; pass <= deficit; pass++)
            {
                for (var i = degree; i >= multiplicity + pass; i--)
                    bezier[i] = TSource.Blend(bezier[i - 1], bezier[i], knots[end], knots[start], knots[start + i - pass + 1]);
                carry[deficit - pass] = bezier[degree];
            }

            for (var i = firstElevated; i <= targetDegree; i++)
                elevated[i] = transform(bezier, targetDegree, i, knots[start], knots[end]);

            // Undo the temporary isolation at the preceding join.
            if (previousDeficit > 1)
                ReconcileJoin(controls, elevated, targetKnots, knotIndex, controlIndex,
                    firstElevated, previousDeficit, targetDegree, knots[start], knots[end]);

            if (start != degree)
                knotIndex += targetDegree - previousDeficit;
            for (var i = firstElevated; i <= lastElevated; i++)
                controls[controlIndex++] = elevated[i];

            if (end < knots.Length - 1)
            {
                carry[..deficit].CopyTo(bezier);
                source.Slice(end - degree + deficit, degree + 1 - deficit).CopyTo(bezier[deficit..]);
                start = end;
                end++;
            }
        }

        if (controlIndex != controls.Length)
            throw new ArithmeticException("Degree elevation produced an inconsistent control count.");
        controls[^1] = transform(source[^1..], 0, 0, knots[^1], knots[^1]);
    }

    internal static void ReconcileJoin<T>(Span<T> controls, Span<T> elevated, ReadOnlySpan<double> knots, int knotIndex,
        int controlIndex, int firstElevated, int deficit, int targetDegree, double join, double nextKnot)
        where T : struct, ISplineControl<T>
    {
        var first = knotIndex - 2;
        var last = knotIndex;
        for (var pass = 1; pass < deficit; pass++)
        {
            var local = last - knotIndex + 1;
            for (int i = first, j = last; j - i > pass; i++, j--, local--)
            {
                if (i < controlIndex)
                    controls[i] = T.Blend(controls[i - 1], controls[i], nextKnot, knots[i], join);
                if (j >= firstElevated)
                {
                    var knot = j - pass <= knotIndex - targetDegree + deficit ? knots[j - pass] : knots[knotIndex - 1];
                    elevated[local] = T.Blend(elevated[local], elevated[local + 1], knot, join, nextKnot);
                }
            }
            first--;
            last++;
        }
    }

    private static T ElevateBezierControl<T>(ReadOnlySpan<T> controls, int targetDegree, int row, double spanStart, double spanEnd)
        where T : struct, ISplineControl<T> => ElevateBernsteinControl(controls, targetDegree, row);

    internal static T ElevateBernsteinControl<T>(ReadOnlySpan<T> controls, int targetDegree, int row)
        where T : struct, ISplineControl<T>
    {
        var degree = controls.Length - 1;
        var increment = targetDegree - degree;
        var first = Math.Max(0, row - increment);
        var last = Math.Min(degree, row);
        // The Bernstein weights are proportional to C(degree,j) * C(increment,row-j).
        // Walk away from the largest weight so the binomial coefficients need never be formed.
        var mode = (int)(((long)row + 1) * (degree + 1) / (targetDegree + 2L));
        mode = Math.Clamp(mode, first, last);
        var result = controls[mode];
        var accumulated = 1d;
        var weight = 1d;
        for (var i = mode - 1; i >= first; i--)
        {
            weight *= ((i + 1d) / (degree - i)) * ((increment - row + i + 1d) / (row - i));
            if (weight == 0)
                break;
            accumulated += weight;
            result = T.Blend(result, controls[i], weight / accumulated);
        }
        weight = 1;
        for (var i = mode + 1; i <= last; i++)
        {
            weight *= ((degree - i + 1d) / i) * ((row - i + 1d) / (increment - row + i));
            if (weight == 0)
                break;
            accumulated += weight;
            result = T.Blend(result, controls[i], weight / accumulated);
        }
        return result;
    }
}
