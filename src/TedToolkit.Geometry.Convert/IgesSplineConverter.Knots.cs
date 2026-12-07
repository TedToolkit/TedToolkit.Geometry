// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts clamp_dir and correct_dir in SolidCore's nurbs/iges.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert;

public static partial class IgesSplineConverter
{
    private static (ControlRows Rows, double[] Knots) ClampAxis(ControlRows source, double[] knots, int degree,
        (double Start, double End) bounds)
    {
        var (start, end) = bounds;
        var spanStart = FindBound(knots, start, afterEqual: true) - 1;
        var spanEnd = FindBound(knots, end, afterEqual: true) - 1;
        var startMultiplicity = spanStart + 1 - FindBound(knots, start);
        var endMultiplicity = spanEnd + 1 - FindBound(knots, end);
        var lastKnot = knots.Length - 1;

        // IGES files may carry one junk knot outside an otherwise repeated end.
        if (spanStart >= degree && startMultiplicity == spanStart)
        {
            knots[0] = start;
            startMultiplicity++;
        }
        if (spanEnd == lastKnot - 1 && endMultiplicity >= degree)
        {
            knots[lastKnot] = end;
            endMultiplicity++;
            spanEnd++;
        }
        if (startMultiplicity == spanStart + 1 && spanEnd == lastKnot && endMultiplicity > degree)
            return (source, knots);

        var firstRow = spanStart - degree;
        var lastRow = spanEnd - endMultiplicity;
        var rowCount = lastRow - firstRow + 1;
        if (firstRow < 0 || lastRow >= source.Count || rowCount <= degree)
            throw new ArithmeticException("The authored interval cannot be clamped to a valid control net.");
        var selected = source.CopyRows(firstRow, rowCount);
        for (var pass = 1; pass <= degree - startMultiplicity; pass++)
            for (var j = 0; j <= degree - pass - startMultiplicity; j++)
            {
                var fraction = InsertionFraction(start, knots[firstRow + pass + j], knots[spanStart + j + 1]);
                selected.BlendRow(j, j + 1, j, fraction);
            }
        var rightStart = spanEnd - degree;
        var rightRow = selected.Count - 1 - degree + endMultiplicity;
        for (var pass = 1; pass <= degree - endMultiplicity; pass++)
            for (var j = degree - pass - endMultiplicity; j >= 0; j--)
            {
                var k = rightRow + pass + j;
                var left = Math.Max(start, knots[rightStart + pass + j]);
                var fraction = InsertionFraction(end, left, knots[spanEnd + j + 1]);
                selected.BlendRow(k, k, k - 1, fraction);
            }

        var result = new double[rowCount + degree + 1];
        result.AsSpan(0, degree + 1).Fill(start);
        knots.AsSpan(spanStart + 1, lastRow - spanStart).CopyTo(result.AsSpan(degree + 1));
        result.AsSpan(rowCount).Fill(end);
        return (selected, result);
    }

    private static (ControlRows Rows, double[] Knots) CorrectAxis(ControlRows rows, double[] knots, int degree)
    {
        var knotCount = knots.Length;
        var rowCount = rows.Count;
        var start = knots[0];
        var end = knots[^1];
        var index = FindBound(knots, start, afterEqual: true);
        while (knots[index] < end)
        {
            var next = index + 1;
            while (next < knotCount && knots[next] == knots[index])
                next++;
            var multiplicity = next - index;
            var excess = multiplicity - degree;
            if (excess > 0)
            {
                var keep = index - 1;
                if (keep + excess >= rowCount)
                    throw new ArithmeticException("An excess IGES knot has no matching control rows.");
                rows.AverageRows(keep, excess + 1);
                rows.MoveRows(keep + excess + 1, keep + 1, rowCount);
                Array.Copy(knots, next, knots, index + degree, knotCount - next);
                knotCount -= excess;
                rowCount -= excess;
                multiplicity = degree;
            }
            index += multiplicity;
        }

        var extraStart = FindBound(knots.AsSpan(0, knotCount), start, afterEqual: true) - degree - 1;
        if (extraStart > 0)
        {
            Array.Copy(knots, degree + 1 + extraStart, knots, degree + 1, knotCount - degree - 1 - extraStart);
            rows.MoveRows(extraStart + 1, 1, rowCount);
            rowCount -= extraStart;
            knotCount -= extraStart;
        }
        var extraEnd = knotCount - FindBound(knots.AsSpan(0, knotCount), end) - degree - 1;
        if (extraEnd > 0)
        {
            rows.MoveRows(rowCount - 1, rowCount - 1 - extraEnd, rowCount);
            rowCount -= extraEnd;
            knotCount -= extraEnd;
        }
        if (rowCount <= degree)
            throw new ArithmeticException("IGES knot correction left too few controls.");
        return rowCount == rows.Count ? (rows, knots) : (rows.CopyRows(0, rowCount), knots[..knotCount]);
    }

    private static double InsertionFraction(double value, double left, double right)
    {
        if (!(left < right && left <= value && value <= right))
            throw new ArithmeticException("The IGES end knot has no nonempty insertion span.");
        var origin = ScaledNumber.From(left);
        return ScaledNumber.From(value).Subtract(origin).Divide(ScaledNumber.From(right).Subtract(origin)).ToDouble();
    }

    private static int FindBound(ReadOnlySpan<double> knots, double value, bool afterEqual = false)
    {
        var low = 0;
        var high = knots.Length;
        while (low < high)
        {
            var middle = low + (high - low) / 2;
            if (knots[middle] < value || afterEqual && knots[middle] == value)
                low = middle + 1;
            else
                high = middle;
        }
        return low;
    }

    // A row view along either axis over the same U-major storage. The dimensions
    // belong to the view, so the V pass never has to transpose the full net.
    private readonly record struct ControlRows(WeightedControl[] Controls, int LaneCount, bool AlongU)
    {
        internal int Count => Controls.Length / LaneCount;

        internal ControlRows OtherAxis() => new(Controls, Count, !AlongU);

        internal ControlRows CopyRows(int first, int length)
        {
            var result = new ControlRows(new WeightedControl[length * LaneCount], LaneCount, AlongU);
            for (var row = 0; row < length; row++)
                for (var lane = 0; lane < LaneCount; lane++)
                    result[row, lane] = this[row + first, lane];
            return result;
        }

        internal void BlendRow(int destination, int first, int second, double alpha)
        {
            if ((uint)first >= (uint)Count || (uint)second >= (uint)Count || (uint)destination >= (uint)Count)
                throw new ArithmeticException("An end knot cannot be inserted into the available controls.");
            for (var lane = 0; lane < LaneCount; lane++)
                this[destination, lane] = this[first, lane].Scale(alpha).Add(this[second, lane].Scale(1 - alpha));
        }

        internal void AverageRows(int first, int length)
        {
            var reciprocal = 1d / length;
            for (var lane = 0; lane < LaneCount; lane++)
            {
                var sum = this[first, lane];
                for (var i = 1; i < length; i++)
                    sum = sum.Add(this[first + i, lane]);
                this[first, lane] = sum.Scale(reciprocal);
            }
        }

        internal void MoveRows(int first, int destination, int end)
        {
            for (var row = first; row < end; row++, destination++)
                for (var lane = 0; lane < LaneCount; lane++)
                    this[destination, lane] = this[row, lane];
        }

        private WeightedControl this[int row, int lane]
        {
            get => Controls[Index(row, lane)];
            set => Controls[Index(row, lane)] = value;
        }

        private int Index(int row, int lane) => AlongU ? row * LaneCount + lane : lane * Count + row;
    }
}
