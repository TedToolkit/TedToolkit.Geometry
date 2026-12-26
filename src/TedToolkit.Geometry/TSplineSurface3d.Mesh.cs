// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/mesh.rs and cage.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A run of grid edges with both endpoint indices included.</summary>
/// <param name="IsColumn">True for constant U, false for constant V.</param>
/// <param name="Line">The fixed knot line index.</param>
/// <param name="From">The lower index in the other direction.</param>
/// <param name="To">The higher index in the other direction.</param>
public readonly record struct TSplineRun(bool IsColumn, int Line, int From, int To);

/// <summary>A visible T-spline cell and the control vertices around it.</summary>
/// <param name="At">The parameter midpoint, usable as a cell pick.</param>
/// <param name="Point">The surface evaluated at the midpoint.</param>
/// <param name="Outline">Control indices counterclockwise from the lower left, including T-junctions.</param>
public readonly record struct TSplineCell(Point2d At, Point3d Point, ImmutableArray<int> Outline);

public sealed partial class TSplineSurface3d
{
    internal const int MaxIndexLines = 4096;
    internal const int MaxGridPoints = 1 << 20;

    internal static void CheckGridSize(int nu, int nv)
    {
        if (nu < 2 || nv < 2)
            throw new ArgumentException("The index mesh needs at least two knot lines per direction.");
        if (nu > MaxIndexLines || nv > MaxIndexLines || (long)nu * nv > MaxGridPoints)
            throw new NotSupportedException("The index mesh exceeds the line or grid point limit.");
    }

    /// <summary>Gets the index-space location of a vertex.</summary>
    /// <param name="vertex">The zero-based index in the control array.</param>
    /// <returns>The column and row indices of the control, including the frame.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The vertex does not belong to this mesh.</exception>
    public (int Column, int Row) GetVertexIndices(int vertex)
    {
        CheckVertex(vertex);
        var position = _mesh.Anchors[vertex];
        return (position % _mesh.Nu, position / _mesh.Nu);
    }

    /// <summary>Gets the authored parameter pair for a control, including the frame.</summary>
    /// <param name="vertex">Zero-based index in the complete control net.</param>
    /// <returns>The two line values, or null if the index does not identify a control.</returns>
    /// <remarks>Frame parameters can lie outside the active chart. A repeated knot can give
    /// distinct vertices the same parameters. Use <see cref="GetVertexIndices"/> to distinguish them.</remarks>
    public Point2d? GetVertexParameter(int vertex)
    {
        if ((uint)vertex >= (uint)_mesh.Anchors.Length)
            return null;
        var (i, j) = GetVertexIndices(vertex);
        return new Point2d(_mesh.U[i], _mesh.V[j]);
    }

    /// <summary>Checks one edge of the index grid, including edges in the frame.</summary>
    /// <param name="column">U line of the start site.</param>
    /// <param name="row">V line of the start site.</param>
    /// <param name="alongU">True for a step to the next column, false for a step to the next row.</param>
    /// <returns>True if the unit edge belongs to an authored run. A run can pass through
    /// sites with no vertex. An edge outside the grid always returns false.</returns>
    public bool HasMeshEdge(int column, int row, bool alongU)
    {
        if ((uint)column >= (uint)_mesh.Nu || (uint)row >= (uint)_mesh.Nv)
            return false;
        var site = row * _mesh.Nu + column;
        return alongU ? column + 1 < _mesh.Nu && _mesh.Rows[site] : row + 1 < _mesh.Nv && _mesh.Columns[site];
    }

    /// <summary>Marks hidden frame vertices by control index.</summary>
    /// <returns>One flag per control, including the hidden corners.</returns>
    public bool[] GetFrameVertices()
    {
        var hidden = new bool[_points.Length];
        for (var k = 0; k < hidden.Length; k++)
        {
            var (i, j) = GetVertexIndices(k);
            hidden[k] = i < DegreeU / 2 || i + DegreeU / 2 >= _mesh.Nu ||
                j < DegreeV / 2 || j + DegreeV / 2 >= _mesh.Nv;
        }
        return hidden;
    }

    /// <summary>Lists the visible segments between consecutive vertices on a cage line.</summary>
    /// <returns>Index pairs in vertex order, first to the right and then upward where present.</returns>
    public (int From, int To)[] GetCageLines()
    {
        var hidden = GetFrameVertices();
        var lines = new List<(int, int)>();
        for (var k = 0; k < hidden.Length; k++)
        {
            if (hidden[k])
                continue;
            var at = _mesh.Anchors[k];
            Next(k, at, 1, _mesh.Rows);
            Next(k, at, _mesh.Nu, _mesh.Columns);
        }
        return lines.ToArray();

        void Next(int from, int position, int step, bool[] edges)
        {
            while (edges[position])
            {
                position += step;
                var to = _mesh.Ids[position];
                if (to < 0)
                    continue;
                if (!hidden[to])
                    lines.Add((from, to));
                break;
            }
        }
    }

    /// <summary>Reads the positive-area cells in the active chart, ordered by row then column.</summary>
    /// <returns>The parameter centers, surface points and surrounding cage polygons.</returns>
    /// <exception cref="ArithmeticException">An evaluation or parameter midpoint is not representable.</exception>
    public TSplineCell[] GetCells()
    {
        var cells = new List<TSplineCell>();
        var ring = ImmutableArray.CreateBuilder<int>();
        foreach (var rect in _mesh.Faces())
        {
            var (u0, u1, v0, v1) = _mesh.Values(rect);
            var u = (u0 + u1) / 2;
            var v = (v0 + v1) / 2;
            if (!(u0 < u1 && v0 < v1 && ActiveSurfaceBounds.Min.X < u && u < ActiveSurfaceBounds.Max.X &&
                ActiveSurfaceBounds.Min.Y < v && v < ActiveSurfaceBounds.Max.Y))
                continue;
            ring.Clear();
            for (var i = rect.Left; i < rect.Right; i++)
                Add(i, rect.Bottom);
            for (var j = rect.Bottom; j < rect.Top; j++)
                Add(rect.Right, j);
            for (var i = rect.Right; i > rect.Left; i--)
                Add(i, rect.Top);
            for (var j = rect.Top; j > rect.Bottom; j--)
                Add(rect.Left, j);
            cells.Add(new(new(u, v), Evaluate(u, v), ring.ToImmutable()));
        }
        return cells.ToArray();

        void Add(int column, int row)
        {
            var id = _mesh.Ids[row * _mesh.Nu + column];
            if (id >= 0)
                ring.Add(id);
        }
    }

    private readonly record struct CellBox(int Left, int Right, int Bottom, int Top);

    // Both edge maps use the lower endpoint as key. Extra false entries on
    // the last row and column make a ray test at the outside edge unambiguous.
    private sealed class Mesh
    {
        internal readonly double[] U;
        internal readonly double[] V;
        internal readonly bool[] Rows;
        internal readonly bool[] Columns;
        internal readonly int[] Ids;
        internal readonly int[] Anchors;
        internal readonly TSplineRun[] Runs;
        internal readonly bool Regular;
        internal int Nu => U.Length;
        internal int Nv => V.Length;

        internal Mesh(ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, ReadOnlySpan<TSplineRun> runs)
        {
            CheckGridSize(knotsU.Length, knotsV.Length);
            if (runs.Length > MaxGridPoints)
                throw new NotSupportedException("The mesh has too many runs.");
            CheckLines(knotsU);
            CheckLines(knotsV);
            U = knotsU.ToArray();
            V = knotsV.ToArray();
            Rows = new bool[Nu * Nv];
            Columns = new bool[Rows.Length];
            Ids = new int[Rows.Length];

            // Prefix sums coalesce overlapping runs without expanding the same
            // unit edge once per request. Reuse the vertex map as scratch.
            ReadRuns(runs, true, Columns);
            ReadRuns(runs, false, Rows);
            var anchors = new List<int>();
            for (var j = 0; j < Nv; j++)
            for (var i = 0; i < Nu; i++)
            {
                var at = j * Nu + i;
                var left = i > 0 && Rows[at - 1];
                var right = Rows[at];
                var down = j > 0 && Columns[at - Nu];
                var up = Columns[at];
                var corner = (i == 0 || i == Nu - 1) && (j == 0 || j == Nv - 1);
                if (left != right && !(down || up) || down != up && !(left || right))
                    throw new ArgumentException($"An edge ends without meeting another at ({i}, {j}).");
                if (!corner && left != right && down != up)
                    throw new ArgumentException($"A face is not rectangular at ({i}, {j}).");
                Ids[at] = -1;
                if ((left || right) && (down || up))
                {
                    Ids[at] = anchors.Count;
                    anchors.Add(at);
                }
            }
            Anchors = anchors.ToArray();
            Runs = ReadMaximalRuns();
            Regular = Runs.Length == Nu + Nv && Array.TrueForAll(Runs,
                run => run.From == 0 && run.To == (run.IsColumn ? Nv : Nu) - 1);
        }

        internal static Mesh Tensor(ReadOnlySpan<double> u, ReadOnlySpan<double> v)
        {
            CheckGridSize(u.Length, v.Length);
            var segments = new TSplineRun[u.Length + v.Length];
            for (var i = 0; i < u.Length; i++)
                segments[i] = new(true, i, 0, v.Length - 1);
            for (var j = 0; j < v.Length; j++)
                segments[u.Length + j] = new(false, j, 0, u.Length - 1);
            return new(u, v, segments);
        }

        private static void CheckLines(ReadOnlySpan<double> knots)
        {
            for (var i = 0; i < knots.Length; i++)
                if (!double.IsFinite(knots[i]) || i > 0 && knots[i] < knots[i - 1])
                    throw new ArgumentException("Index values must be finite and nondecreasing.", nameof(knots));
        }

        private void ReadRuns(ReadOnlySpan<TSplineRun> runs, bool column, bool[] edges)
        {
            var count = column ? Nu : Nv;
            var length = column ? Nv : Nu;
            var stride = column ? Nu : 1;
            var pitch = column ? 1 : Nu;
            foreach (var run in runs)
            {
                if (run.IsColumn != column)
                    continue;
                if (run.Line < 0 || run.Line >= count || run.From < 0 || run.From >= run.To || run.To >= length)
                    throw new ArgumentException("A run lies outside the index mesh.", nameof(runs));
                var start = run.Line * pitch;
                Ids[start + run.From * stride]++;
                Ids[start + run.To * stride]--;
            }
            for (var line = 0; line < count; line++)
            {
                var full = line == 0 || line + 1 == count;
                var present = 0;
                var used = false;
                for (var i = 0; i < length; i++)
                {
                    var at = line * pitch + i * stride;
                    present += Ids[at];
                    Ids[at] = 0;
                    edges[at] = present > 0;
                    if (full && i + 1 < length && !edges[at])
                        throw new ArgumentException("The mesh needs a closed outer rectangle.", nameof(runs));
                    used |= edges[at];
                }
                if (!used)
                    throw new ArgumentException("Each index line must carry at least one edge.", nameof(runs));
            }
        }

        private TSplineRun[] ReadMaximalRuns()
        {
            var runs = new List<TSplineRun>();
            Append(true, Nu, Nv, Nu, 1, Columns);
            Append(false, Nv, Nu, 1, Nu, Rows);
            return runs.ToArray();

            void Append(bool column, int lines, int length, int stride, int pitch, bool[] edges)
            {
                for (var line = 0; line < lines; line++)
                {
                    var start = -1;
                    for (var k = 0; k < length; k++)
                    {
                        if (edges[line * pitch + k * stride])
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

        internal void RequireFrame(int hu, int hv)
        {
            if (Nu < 2 * hu + 2 || Nv < 2 * hv + 2 || !(U[hu] < U[^(hu + 1)] && V[hv] < V[^(hv + 1)]))
                throw new ArgumentException("The mesh has no active domain for the requested degrees.");
            for (var j = 0; j < Nv - 1; j++)
                for (var i = 0; i <= hu; i++)
                    if (!Columns[j * Nu + i] || !Columns[j * Nu + Nu - 1 - i])
                        throw new ArgumentException("The outer and frame columns must be complete.");
            for (var i = 0; i < Nu - 1; i++)
                for (var j = 0; j <= hv; j++)
                    if (!Rows[j * Nu + i] || !Rows[(Nv - 1 - j) * Nu + i])
                        throw new ArgumentException("The outer and frame rows must be complete.");
        }

        internal void Trace(int anchor, bool alongU, Span<ushort> result)
        {
            var grid = alongU ? U : V;
            var at = alongU ? anchor % Nu : anchor / Nu;
            var origin = alongU ? anchor - at : anchor % Nu;
            var step = alongU ? 1 : Nu;
            var middle = result.Length / 2;
            result[middle] = (ushort)at;
            for (var direction = -1; direction <= 1; direction += 2)
            {
                var i = at;
                var slot = middle;
                for (var k = 0; k < middle; k++)
                {
                    while (i + direction >= 0 && i + direction < grid.Length)
                    {
                        i += direction;
                        var node = origin + step * i;
                        if (alongU ? Columns[node] || node >= Nu && Columns[node - Nu] :
                            Rows[node] || node % Nu > 0 && Rows[node - 1])
                            break;
                    }
                    slot += direction;
                    result[slot] = (ushort)i;
                }
            }
            if (!(grid[result[0]] < grid[result[^1]]))
                throw new ArgumentException("A vertex has an empty blending support.");

        }

        internal IEnumerable<CellBox> Faces()
        {
            for (var j = 0; j < Nv - 1; j++)
            for (var i = 0; i < Nu - 1; i++)
            {
                var at = j * Nu + i;
                if (!Columns[at] || !Rows[at])
                    continue;
                var x = i + 1;
                var y = j + 1;
                while (!Columns[j * Nu + x])
                    x++;
                while (!Rows[y * Nu + i])
                    y++;
                yield return new(i, x, j, y);
            }
        }

        internal CellBox Pick(Point2d pick)
        {
            foreach (var cell in Faces())
                if (U[cell.Left] < pick.X && pick.X < U[cell.Right] && V[cell.Bottom] < pick.Y && pick.Y < V[cell.Top])
                    return cell;
            throw new ArgumentException("The parameter point must lie strictly inside a grid cell.", nameof(pick));
        }

        internal (double U0, double U1, double V0, double V1) Values(CellBox box) =>
            (U[box.Left], U[box.Right], V[box.Bottom], V[box.Top]);
    }
}
