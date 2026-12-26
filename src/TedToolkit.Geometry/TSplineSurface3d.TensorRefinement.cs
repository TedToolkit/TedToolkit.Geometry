// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tspline/cage.rs::as_one_tensor, tspline/refine.rs::{close,check,split}
// and parameter_line.rs::{split_basis,split_knots} in solidcore-nurbs.

namespace TedToolkit.Geometry;

public sealed partial class TSplineSurface3d
{
    private const int MaxTensorCuts = 1 << 12;
    private const int MaxTensorSteps = 1 << 22;

    /// <summary>Extends every interior grid line across the cage without changing its surface.</summary>
    /// <returns>A complete T-mesh, or this surface if already regular or if the lines cannot be completed.</returns>
    /// <remarks>Each local basis is split by knot insertion in homogeneous coordinates.
    /// This preserves rational geometry and the authored parameterization. The result
    /// can require more controls than the original cage. Repeated interior lines,
    /// more than 4096 cuts, excessive refinement work or unusable controls keep
    /// the original cage. Check <see cref="IsRegular"/> before <see cref="ToTensor"/>.</remarks>
    public TSplineSurface3d AsOneTensor()
    {
        if (IsRegular)
            return this;

        // These cuts are all at existing interior index lines and cover the
        // entire opposite axis, including its frame. A repeated interior value
        // cannot identify a unique cut line. The frame is already complete.
        var u = TensorCuts(KnotsU, DegreeU);
        var v = TensorCuts(KnotsV, DegreeV);
        if (u < 0 || v < 0 || u + v > MaxTensorCuts)
            return this;

        // On the resulting full grid every ray crosses every line. Only the
        // missing-knot violation can remain, so neither further face cuts nor
        // T-junction extensions are needed. Keep the native ordered sweeps:
        // a child can land on another record still to be split in this pass.
        var records = new SortedDictionary<TensorRecord, HomogeneousPoint3d>();
        var controls = WeightedControls;
        for (var i = 0; i < controls.Length; i++)
        {
            var (s, t) = GetLocalKnotIndices(i);
            records.Add(new(s, t), controls[i]);
        }

        var remaining = MaxTensorSteps;
        while (true)
        {
            if (records.Count > remaining)
                return this;
            remaining -= records.Count;
            var changed = false;
            foreach (var record in records.Keys.ToArray())
            {
                var station = MissingTensorLine(record.U);
                var alongU = station >= 0;
                if (!alongU)
                    station = MissingTensorLine(record.V);
                if (station < 0)
                    continue;
                changed = true;
                var value = records[record];
                records.Remove(record);
                SplitTensorRecord(record, value, alongU, station, alongU ? KnotsU : KnotsV, records);
            }
            if (!changed)
                break;
        }

        // The native second scan also charges one check per final record.
        var netSize = KnotsU.Length * KnotsV.Length;
        if (records.Count != netSize || records.Count > remaining)
            return this;
        var net = new HomogeneousPoint3d[netSize];
        foreach (var (record, point) in records)
        {
            var i = record.U[record.U.Length / 2];
            var j = record.V[record.V.Length / 2];
            var at = j * KnotsU.Length + i;
            if (net[at].Weight != 0)
                return this;
            net[at] = point;
        }
        try
        {
            return CreateHomogeneousGrid(DegreeU, DegreeV, KnotsU, KnotsV, net);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            // as_one_tensor retains the original when the refined mesh fails
            // the same positive-weight and support checks as an authored grid.
            return this;
        }
    }

    private static int TensorCuts(ReadOnlySpan<double> knots, int degree)
    {
        var low = degree / 2;
        var high = knots.Length - 1 - low;
        var count = 0;
        for (var i = low + 1; i < high; i++)
            if (knots[low] < knots[i] && knots[i] < knots[high])
            {
                if (knots[i] == knots[i - 1])
                    return -1;
                count++;
            }
        return count;
    }

    // Compare index lines from the anchor outward, positive ray first. At
    // an end the repeated boundary index is already in the local vector.
    private static int MissingTensorLine(int[] lines)
    {
        var middle = lines.Length / 2;
        for (var i = middle + 1; i < lines.Length; i++)
            if (lines[i] > lines[i - 1] + 1)
                return lines[i - 1] + 1;
        for (var i = middle - 1; i >= 0; i--)
            if (lines[i] < lines[i + 1] - 1)
                return lines[i + 1] - 1;
        return -1;
    }

    // One incident basis becomes two overlapping bases on the expanded local
    // vector. Their coefficients are not complementary: they have different
    // denominators, and one or both can be exactly one.
    private static void SplitTensorRecord(TensorRecord record, HomogeneousPoint3d value, bool alongU,
        int line, ReadOnlySpan<double> knots, SortedDictionary<TensorRecord, HomogeneousPoint3d> records)
    {
        var indices = alongU ? record.U : record.V;
        var merged = new int[indices.Length + 1];
        // A missing line lies strictly between two adjacent indices.
        var at = ~indices.AsSpan().BinarySearch(line);
        indices.AsSpan(0, at).CopyTo(merged);
        merged[at] = line;
        indices.AsSpan(at).CopyTo(merged.AsSpan(at + 1));

        var first = knots[indices[0]];
        var second = knots[indices[1]];
        var penultimate = knots[indices[^2]];
        var last = knots[indices[^1]];
        var cut = knots[line];
        if (knots[merged[0]] < knots[merged[^2]])
            Accumulate(merged[..^1], cut >= penultimate ? 1 : (cut - first) / (penultimate - first));
        if (knots[merged[1]] < knots[merged[^1]])
            Accumulate(merged[1..], cut <= second ? 1 : (last - cut) / (last - second));

        void Accumulate(int[] part, double factor)
        {
            if (factor == 0)
                return;
            var key = alongU ? new TensorRecord(part, record.V) : new TensorRecord(record.U, part);
            records.TryGetValue(key, out var prior);
            records[key] = new(prior.Numerator.Add(value.Numerator.Scale(factor)), prior.Weight + value.Weight * factor);
        }
    }

    // Lexicographic knot-index order also fixes the accumulation order for
    // floating-point coefficients shared by several old basis functions.
    private sealed class TensorRecord(int[] u, int[] v) : IComparable<TensorRecord>
    {
        internal int[] U { get; } = u;
        internal int[] V { get; } = v;

        public int CompareTo(TensorRecord? other)
        {
            if (other is null)
                return 1;
            var order = U.AsSpan().SequenceCompareTo(other.U);
            return order == 0 ? V.AsSpan().SequenceCompareTo(other.V) : order;
        }
    }
}
