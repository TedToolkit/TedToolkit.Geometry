// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/refine.rs::{cut_column,close,check,extend_t_junction}
// and mesh.rs::{face_of_cell,split_column_at,split_row_at}.

namespace TedToolkit.Geometry;

/// <summary>A parameter line restricted to a segment of the T-mesh.</summary>
/// <param name="IsColumn">True for constant U, false for constant V.</param>
/// <param name="Line">A parameter strictly inside the active interval of the constant axis.</param>
/// <param name="From">Start of the cut along the other axis.</param>
/// <param name="To">End of the cut, strictly greater than <paramref name="From"/>.</param>
public readonly record struct TSplineCut(bool IsColumn, double Line, double From, double To);

public sealed partial class TSplineSurface3d
{
    /// <summary>Inserts local knot lines without changing the rational surface or its chart.</summary>
    /// <param name="cuts">Up to 4,096 ordered cuts. A cut on a unique existing line extends its runs.</param>
    /// <param name="cancellationToken">Cancels between cuts and during mesh closure.</param>
    /// <returns>A refined surface with the same parameterization. An empty list retains this surface.</returns>
    /// <remarks>
    /// Each cut traverses every face it overlaps. A clamped frame of zero width is included at a cut end.
    /// Further faces may split to represent every old blending function on the new mesh.
    /// If <see cref="IsAnalysisSuitable"/> is true, the result retains that property.
    /// Unlike <see cref="SplitCells"/>, this is a shape-preserving operation on the kernel net.
    /// </remarks>
    /// <exception cref="ArgumentException">A cut is invalid, a new line misses every cell or the resulting mesh or controls are invalid.</exception>
    /// <exception cref="NotSupportedException">An interior station is ambiguous, the work or grid limits are exceeded,
    /// or a new vertex has no blending function.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public TSplineSurface3d Refine(ReadOnlySpan<TSplineCut> cuts, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (cuts.Length > MaxTensorCuts)
            throw new NotSupportedException("Refinement accepts at most 4,096 cuts.");
        // The no-cut case still pays for two scans at the native point limit.
        if (cuts.IsEmpty)
            return this;

        // Reserve line indices once. An empty line has no edges, so it cannot
        // affect which face a preceding cut traverses. Requests still act in
        // authored order, extending rather than inserting a unique old station.
        var u = PlanLines(KnotsU, cuts, true, ActiveSurfaceBounds.U, out var mapU);
        var v = PlanLines(KnotsV, cuts, false, ActiveSurfaceBounds.V, out var mapV);
        CheckGridSize(u.Length, v.Length);
        var grid = new RefinementGrid(u, v);
        foreach (var run in Runs)
        {
            var across = run.IsColumn ? mapU : mapV;
            var along = run.IsColumn ? mapV : mapU;
            grid.Mark(run.IsColumn, across[run.Line], along[run.From], along[run.To]);
        }
        foreach (var cut in cuts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            grid.Cut(cut);
        }

        // Keep the authored homogeneous coefficients, including the weight.
        // Different vertices have distinct anchor indices even at equal knots.
        var records = new SortedDictionary<TensorRecord, HomogeneousPoint3d>();
        for (var k = 0; k < _controls.Length; k++)
        {
            if ((k & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var (s, t) = GetLocalKnotIndices(k);
            for (var i = 0; i < s.Length; i++)
                s[i] = mapU[s[i]];
            for (var j = 0; j < t.Length; j++)
                t[j] = mapV[t[j]];
            records.Add(new(s, t), _controls[k]);
        }

        var preserve = HorizontalConflict(_mesh, DegreeU, DegreeV, cancellationToken) < 0;
        while (true)
        {
            CloseLocalRefinement(grid, records, cancellationToken);
            var mesh = grid.Snapshot();
            var anchor = preserve ? HorizontalConflict(mesh, DegreeU, DegreeV, cancellationToken) : -1;
            if (anchor < 0)
                return ReadRefinedNet(mesh, records, cancellationToken);

            // Extend the horizontal junction across the neighbouring face
            // on its missing side. The next closure gets a fresh step budget.
            var i = anchor % mesh.Nu;
            var j = anchor / mesh.Nu;
            grid.Extend(false, j, mesh.Rows[anchor] ? i - 1 : i);
        }
    }

    private static double[] PlanLines(ReadOnlySpan<double> original, ReadOnlySpan<TSplineCut> cuts, bool column,
        ParameterInterval domain, out int[] map)
    {
        var inserted = new SortedSet<double>();
        foreach (var cut in cuts)
        {
            if (cut.IsColumn != column)
                continue;
            if (!(double.IsFinite(cut.Line) && double.IsFinite(cut.From) && double.IsFinite(cut.To) && cut.From < cut.To &&
                domain.Min < cut.Line && cut.Line < domain.Max))
                throw new ArgumentException("A cut needs an interior station and a finite increasing range.", nameof(cuts));
            var index = original.BinarySearch(cut.Line);
            if (index < 0)
                inserted.Add(cut.Line);
            else if (original[index - 1] == cut.Line || original[index + 1] == cut.Line)
                throw new NotSupportedException("An authored multiple knot cannot identify a unique line for refinement.");
        }

        map = new int[original.Length];
        var result = new double[original.Length + inserted.Count];
        var old = 0;
        var at = 0;
        foreach (var line in inserted)
        {
            while (original[old] < line)
            {
                map[old] = at;
                result[at++] = original[old++];
            }
            result[at++] = line;
        }
        while (old < original.Length)
        {
            map[old] = at;
            result[at++] = original[old++];
        }
        return result;
    }

    private TSplineSurface3d ReadRefinedNet(Mesh mesh, SortedDictionary<TensorRecord, HomogeneousPoint3d> records,
        CancellationToken token)
    {
        var net = new HomogeneousPoint3d[mesh.Anchors.Length];
        foreach (var (record, control) in records)
        {
            token.ThrowIfCancellationRequested();
            var anchor = record.V[record.V.Length / 2] * mesh.Nu + record.U[record.U.Length / 2];
            var id = mesh.Ids[anchor];
            if (id < 0 || net[id].Weight != 0)
                throw new ArgumentException("The blending records do not identify unique mesh vertices.");
            net[id] = control;
        }
        if (records.Count != net.Length)
            throw new NotSupportedException("A refined vertex has no blending function.");
        return new(DegreeU, DegreeV, mesh, net);
    }

    // A sweep visits only the keys which were present at its start. If the
    // mesh needs an edge, defer it until every last missing knot has been
    // inserted into the records. U precedes V, then the positive ray first.
    private static void CloseLocalRefinement(RefinementGrid grid,
        SortedDictionary<TensorRecord, HomogeneousPoint3d> records, CancellationToken token)
    {
        var remaining = MaxTensorSteps;
        while (true)
        {
            Charge();
            var split = false;
            LocalFix? extension = null;
            foreach (var key in records.Keys.ToArray())
            {
                token.ThrowIfCancellationRequested();
                if (grid.Check(key) is not { } fix)
                    continue;
                if (!fix.Split)
                {
                    extension ??= fix;
                    continue;
                }
                split = true;
                var value = records[key];
                records.Remove(key);
                SplitTensorRecord(key, value, fix.Column, fix.Line, fix.Column ? grid.U : grid.V, records);
            }
            if (split)
                continue;
            // With no insertion the keys and the grid are unchanged. Reuse
            // the first mesh fix from this sweep but charge both native scans.
            Charge();
            if (extension is not { } next)
                return;
            grid.Extend(next.Column, next.Line, next.At);
        }

        void Charge()
        {
            token.ThrowIfCancellationRequested();
            if (records.Count > remaining)
                throw new NotSupportedException("The local refinement closure exceeds 4,194,304 record checks.");
            remaining -= records.Count;
        }
    }

    private readonly record struct LocalFix(bool Split, bool Column, int Line, int At);

    private sealed class RefinementGrid(double[] u, double[] v)
    {
        internal double[] U => u;
        internal double[] V => v;
        private readonly bool[] _rows = new bool[u.Length * v.Length];
        private readonly bool[] _columns = new bool[u.Length * v.Length];

        internal void Mark(bool column, int line, int start, int end)
        {
            if (column)
                for (var j = start; j < end; j++)
                    _columns[j * u.Length + line] = true;
            else
                _rows.AsSpan(line * u.Length + start, end - start).Fill(true);
        }

        internal void Cut(TSplineCut cut)
        {
            var column = cut.IsColumn;
            var line = Array.BinarySearch(column ? u : v, cut.Line);
            var axis = column ? v : u;
            var added = false;
            for (var k = 0; k < axis.Length - 1; k++)
            {
                if (HasEdge(column, line, k))
                {
                    added = true;
                    continue;
                }
                var (start, end) = Face(column, line, k);
                var a = axis[start];
                var b = axis[end];
                if (Math.Min(b, cut.To) > Math.Max(a, cut.From) || a == b && cut.From <= a && b <= cut.To)
                {
                    Mark(column, line, start, end);
                    added = true;
                }
                k = end - 1;
            }
            if (!added)
                throw new ArgumentException("The new line crosses no face.", nameof(cut));
        }

        private bool HasEdge(bool column, int line, int along) =>
            column ? _columns[along * u.Length + line] : _rows[line * u.Length + along];

        private (int Start, int End) Face(bool column, int line, int along)
        {
            var length = column ? v.Length : u.Length;
            var first = Math.Min(along, length - 2);
            var last = first + 1;
            // The station lies inside a face or on its low side. Follow
            // the strip just beyond it to the two crossing edges.
            var across = Math.Min(line, (column ? u.Length : v.Length) - 2);
            while (first > 0 && !HasEdge(!column, first, across))
                first--;
            while (last < length - 1 && !HasEdge(!column, last, across))
                last++;
            return (first, last);
        }

        internal void Extend(bool column, int line, int at)
        {
            var (start, end) = Face(column, line, at);
            Mark(column, line, start, end);
        }

        internal LocalFix? Check(TensorRecord record)
        {
            var i = record.U[record.U.Length / 2];
            var j = record.V[record.V.Length / 2];
            var a = Compare(record.U, true, i, j);
            if (a is not null)
                return a;
            var b = Compare(record.V, false, j, i);
            if (b is not null)
                return b;
            if (!OnLine(true, i, j))
                return new(false, true, i, j);
            if (!OnLine(false, j, i))
                return new(false, false, j, i);
            return null;
        }

        private LocalFix? Compare(int[] lines, bool column, int anchor, int at)
        {
            var count = column ? u.Length : v.Length;
            var mid = lines.Length / 2;
            for (var direction = 1; direction >= -1; direction -= 2)
            {
                var line = anchor;
                for (var step = 1; step <= mid; step++)
                {
                    while (line + direction >= 0 && line + direction < count)
                    {
                        line += direction;
                        if (OnLine(column, line, at))
                            break;
                    }
                    var old = lines[mid + step * direction];
                    if (line != old)
                        return line * direction < old * direction
                            ? new(true, column, line, at)
                            : new(false, column, old, at);
                }
            }
            return null;
        }

        private bool OnLine(bool column, int line, int at) =>
            HasEdge(column, line, at) || at > 0 && HasEdge(column, line, at - 1);

        internal Mesh Snapshot()
        {
            var runs = new List<TSplineRun>();
            Append(true, u.Length, v.Length);
            Append(false, v.Length, u.Length);
            return new(u, v, runs.ToArray());

            void Append(bool column, int count, int length)
            {
                for (var line = 0; line < count; line++)
                {
                    var start = -1;
                    for (var k = 0; k < length; k++)
                    {
                        if (HasEdge(column, line, k))
                        {
                            if (start < 0)
                                start = k;
                        }
                        else if (start >= 0)
                        {
                            runs.Add(new(column, line, start, k));
                            start = -1;
                        }
                    }
                }
            }
        }
    }
}
