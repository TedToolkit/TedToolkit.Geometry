// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/cage.rs::{split_square,merge_squares,
// edge_shares,Edges} and doc/src/tspline_surface.rs::{moved,split,merge}.

namespace TedToolkit.Geometry;

/// <summary>An offset of one visible control in the coordinate system of the cage.</summary>
/// <param name="Vertex">A control index in the complete mesh, including its frame.</param>
/// <param name="Offset">The displacement in model units.</param>
public readonly record struct TSplineControlShift(int Vertex, Vector3d Offset);

public sealed partial class TSplineSurface3d
{
    private const int MaximumEditCount = 1024;
    private const int MaximumAuthoredPoints = 1 << 14;

    /// <summary>Offsets visible controls and propagates edge displacements to the hidden cubic frame.</summary>
    /// <param name="moves">At most 16,384 picks with local offsets. Multiple picks of a vertex accumulate in order.</param>
    /// <returns>A new surface with the same mesh and weights.</returns>
    /// <remarks>Local cage edits accept linear and cubic degrees, at most 1,024 lines each way,
    /// 32,768 runs and 16,384 vertices. Every coordinate must remain within 100,000 model units of zero.</remarks>
    /// <exception cref="ArgumentException">A picked point is hidden or absent, or a move is nonfinite.</exception>
    /// <exception cref="NotSupportedException">The net exceeds the authoring limits.</exception>
    public TSplineSurface3d MoveControlPoints(ReadOnlySpan<TSplineControlShift> moves)
    {
        if (moves.Length > MaximumAuthoredPoints)
            throw new ArgumentException("Too many control shifts.", nameof(moves));
        RequireEditableCage();
        var hidden = GetFrameVertices();
        var delta = new Vector3d[_points.Length];
        foreach (var (vertex, offset) in moves)
        {
            if (vertex < 0 || vertex >= delta.Length || hidden[vertex] || !offset.IsFinite)
                throw new ArgumentException("Each finite offset must pick a visible cage point.", nameof(moves));
            delta[vertex] = delta[vertex].Add(offset);
        }

        // Rows first, then columns including the side frame points just moved.
        // At a corner the column rule carries the row displacement into the frame.
        if (DegreeU == 3)
            for (var row = DegreeV / 2; row < _mesh.Nv - DegreeV / 2; row++)
                ShareEnds(row * _mesh.Nu, 1, _mesh.U, true, delta);
        if (DegreeV == 3)
            for (var column = 0; column < _mesh.Nu; column++)
                ShareEnds(column, _mesh.Nu, _mesh.V, false, delta);
        var moved = new Point3d[_points.Length];
        for (var k = 0; k < moved.Length; k++)
            moved[k] = _points[k].Along(delta[k], 1);
        var result = new TSplineSurface3d(DegreeU, DegreeV, _mesh, moved, _weights);
        result.RequireEditableCage();
        return result;
    }

    private void ShareEnds(int origin, int stride, double[] grid, bool alongU, Vector3d[] delta)
    {
        for (var side = 0; side < 2; side++)
        {
            var line = side == 0 ? 1 : grid.Length - 2;
            var direction = side == 0 ? 1 : -1;
            var frame = _mesh.Ids[origin + (line - direction) * stride];
            var edge = _mesh.Ids[origin + line * stride];
            if (frame < 0 || edge < 0)
                continue;
            var inside = line + direction;
            while (_mesh.Ids[origin + inside * stride] < 0)
                inside += direction;
            var inner = _mesh.Ids[origin + inside * stride];
            var nf = Value(frame);
            if (nf > 0)
                delta[frame] = delta[frame].Add(delta[edge].Scale((1 - Value(edge)) / nf)
                    .Subtract(delta[inner].Scale(Value(inner) / nf)));

            double Value(int index)
            {
                Span<double> knots = stackalloc double[5];
                Span<double> result = stackalloc double[1];
                CopyKnots(alongU ? LocalU(index) : LocalV(index), grid, knots);
                SplineKnots.EvaluateLocalBasisDerivatives(knots, grid[line], result,
                    side == 0 ? SplineKnotSide.Right : SplineKnotSide.Left);
                return result[0];
            }
        }
    }

    /// <summary>Splits the picked cells into four in pick order, interpolating new controls on the current cage.</summary>
    /// <param name="picks">One through 1,024 parameter points strictly inside cells. Each pick sees earlier splits.</param>
    /// <returns>A new cage. A local split changes nearby blending functions and can change the surface.</returns>
    /// <remarks>The same authoring limits as <see cref="MoveControlPoints"/> apply.</remarks>
    /// <exception cref="ArgumentException">A pick is on a boundary or a new vertex cannot be constructed.</exception>
    /// <exception cref="NotSupportedException">The edit exceeds the cage or grid limits.</exception>
    public TSplineSurface3d SplitCells(ReadOnlySpan<Point2d> picks)
    {
        if (picks.Length is < 1 or > MaximumEditCount)
            throw new ArgumentException("Split one through 1,024 cells in a single edit.", nameof(picks));
        RequireEditableCage();
        var current = this;
        foreach (var pick in picks)
            current = current.SplitCell(pick);
        current.RequireEditableCage();
        return current;
    }

    private TSplineSurface3d SplitCell(Point2d pick)
    {
        var (u0, u1, v0, v1) = _mesh.Values(_mesh.Pick(pick));
        var um = (u0 + u1) / 2;
        var vm = (v0 + v1) / 2;
        var controls = ControlLookup();
        var bottom = Between(controls, false, v0, um);
        var top = Between(controls, false, v1, um);
        var left = Between(controls, true, u0, vm);
        var right = Between(controls, true, u1, vm);
        var middle = InterpolateCage(bottom, top, (vm - v0) / (v1 - v0));

        var u = InsertLine(_mesh.U, um, out var x);
        var v = InsertLine(_mesh.V, vm, out var y);
        CheckGridSize(u.Length, v.Length);
        var i0 = Array.IndexOf(u, u0);
        var i1 = Array.IndexOf(u, u1);
        var j0 = Array.IndexOf(v, v0);
        var j1 = Array.IndexOf(v, v1);
        var runs = new List<TSplineRun>(_mesh.Runs.Length + 2);
        foreach (var run in _mesh.Runs)
        {
            var along = run.IsColumn ? v : u;
            var across = run.IsColumn ? u : v;
            var oldAlong = run.IsColumn ? _mesh.V : _mesh.U;
            var oldAcross = run.IsColumn ? _mesh.U : _mesh.V;
            runs.Add(new(run.IsColumn, Shift(run.Line, oldAcross, across, run.IsColumn ? x : y),
                Shift(run.From, oldAlong, along, run.IsColumn ? y : x),
                Shift(run.To, oldAlong, along, run.IsColumn ? y : x)));
        }
        controls.TryAdd((um, v0), bottom);
        controls.TryAdd((um, v1), top);
        controls.TryAdd((u0, vm), left);
        controls.TryAdd((u1, vm), right);
        controls.TryAdd((um, vm), middle);

        // On a boundary, carry the cut through the hidden band. Each hidden
        // intersection takes its own interpolant on that particular frame line.
        AddCut(true, x, j0, j1, v, DegreeV / 2, um);
        AddCut(false, y, i0, i1, u, DegreeU / 2, vm);
        return RebuildCage(new(u, v, runs.ToArray()), controls);

        void AddCut(bool column, int line, int start, int end, double[] axis, int frame, double value)
        {
            var low = start == frame ? 0 : start;
            var high = end + frame == axis.Length - 1 ? axis.Length - 1 : end;
            runs.Add(new(column, line, low, high));
            for (var k = low; k <= high; k++)
            {
                if (start <= k && k <= end)
                    continue;
                var key = column ? (value, axis[k]) : (axis[k], value);
                var extra = Between(controls, !column, axis[k], value);
                controls.TryAdd(key, extra);
            }
        }

        static int Shift(int index, double[] oldLines, double[] newLines, int cut) =>
            oldLines.Length < newLines.Length && index >= cut ? index + 1 : index;
    }

    private static double[] InsertLine(double[] lines, double value, out int index)
    {
        index = Array.IndexOf(lines, value);
        if (index >= 0)
            return lines;
        index = Array.FindIndex(lines, knot => knot > value);
        if (index <= 0)
            throw new ArgumentException("A split lies outside the grid.");
        var updated = new double[lines.Length + 1];
        lines.AsSpan(0, index).CopyTo(updated);
        updated[index] = value;
        lines.AsSpan(index).CopyTo(updated.AsSpan(index + 1));
        return updated;
    }

    /// <summary>Combines a rectangular selection of distinct cells and discards only the interior edges and vertices.</summary>
    /// <param name="picks">Two through 1,024 parameter points inside at least two cells in this mesh.</param>
    /// <returns>A new surface retaining the controls at surviving vertices.</returns>
    /// <remarks>This operation also removes lines left solely in the frame. The authoring limits of
    /// <see cref="MoveControlPoints"/> apply to both the source and the resulting net.</remarks>
    /// <exception cref="ArgumentException">A pick is outside a cell or the selection does not fill its rectangle.</exception>
    /// <exception cref="NotSupportedException">The edit exceeds the supported mesh budgets.</exception>
    public TSplineSurface3d MergeCells(ReadOnlySpan<Point2d> picks)
    {
        if (picks.Length is < 2 or > MaximumEditCount)
            throw new ArgumentException("Merge two through 1,024 cells in a single edit.", nameof(picks));
        RequireEditableCage();
        var chosen = new HashSet<CellBox>();
        double x0 = double.PositiveInfinity, x1 = double.NegativeInfinity;
        double y0 = double.PositiveInfinity, y1 = double.NegativeInfinity;
        var area = 0d;
        foreach (var pick in picks)
        {
            var cell = _mesh.Pick(pick);
            if (!chosen.Add(cell))
                continue;
            var (u0, u1, v0, v1) = _mesh.Values(cell);
            x0 = Math.Min(x0, u0);
            x1 = Math.Max(x1, u1);
            y0 = Math.Min(y0, v0);
            y1 = Math.Max(y1, v1);
            area += (u1 - u0) * (v1 - v0);
        }
        var whole = (x1 - x0) * (y1 - y0);
        if (chosen.Count < 2 || !(Math.Abs(area - whole) <= 1e-9 * whole))
            throw new ArgumentException("At least two distinct cells must cover one rectangle.", nameof(picks));

        // Delete only the unit edges inside the chosen rectangle. A line through
        // an adjoining cell still carries its edge there and must stay.
        var retained = new List<TSplineRun>();
        var keepU = new bool[_mesh.Nu];
        var keepV = new bool[_mesh.Nv];
        foreach (var run in _mesh.Runs)
        {
            var k = run.IsColumn ? _mesh.V : _mesh.U;
            var p = run.IsColumn ? _mesh.U[run.Line] : _mesh.V[run.Line];
            var inside = run.IsColumn ? x0 < p && p < x1 : y0 < p && p < y1;
            var low = run.IsColumn ? y0 : x0;
            var high = run.IsColumn ? y1 : x1;
            var frame = (run.IsColumn ? DegreeV : DegreeU) / 2;
            for (var a = run.From; a < run.To; a++)
            {
                if (inside && k[a] >= low && k[a + 1] <= high)
                    continue;
                retained.Add(new(run.IsColumn, run.Line, a, a + 1));
                if (a >= frame && a + 1 + frame < k.Length)
                    (run.IsColumn ? keepU : keepV)[run.Line] = true;
            }
        }
        var u = CompactAxis(_mesh.U, keepU, out var mapU);
        var v = CompactAxis(_mesh.V, keepV, out var mapV);
        var runs = new List<TSplineRun>();
        foreach (var run in retained)
        {
            var lines = run.IsColumn ? mapU : mapV;
            var along = run.IsColumn ? mapV : mapU;
            if (lines[run.Line] >= 0 && along[run.From] >= 0)
                runs.Add(new(run.IsColumn, lines[run.Line], along[run.From], along[run.From] + 1));
        }
        return RebuildCage(new(u, v, runs.ToArray()), ControlLookup());

        static double[] CompactAxis(double[] source, bool[] keep, out int[] map)
        {
            map = new int[keep.Length];
            var values = new List<double>();
            for (var i = 0; i < keep.Length; i++)
            {
                map[i] = keep[i] ? values.Count : -1;
                if (keep[i])
                    values.Add(source[i]);
            }
            return values.ToArray();
        }
    }

    internal void RequireEditableCage()
    {
        if (DegreeU is not (1 or 3) || DegreeV is not (1 or 3) ||
            _mesh.Nu > 1024 || _mesh.Nv > 1024 || _points.Length > MaximumAuthoredPoints ||
            _mesh.Runs.Length > 2 * MaximumAuthoredPoints)
            throw new NotSupportedException("The cage exceeds the linear or cubic editing budget.");
        foreach (var p in _points)
            if (p.MaximumMagnitude > 100_000)
                throw new NotSupportedException("An editable control must stay within 100,000 units per coordinate.");
    }

    // Edges::of indexes the projected controls by their knot values, not their old
    // array positions. A crossing which already exists wins over a new blend.
    private readonly record struct CageValue(Point3d Point, double Weight);

    private Dictionary<(double U, double V), CageValue> ControlLookup()
    {
        var values = new Dictionary<(double, double), CageValue>(_points.Length);
        for (var k = 0; k < _points.Length; k++)
        {
            var (i, j) = GetVertexIndices(k);
            values[(_mesh.U[i], _mesh.V[j])] = new(ProjectedControl(k), _weights[k]);
        }
        return values;
    }

    private static CageValue InterpolateCage(CageValue a, CageValue b, double fraction) =>
        new(a.Point.Along(b.Point.OffsetFrom(a.Point), fraction), a.Weight + (b.Weight - a.Weight) * fraction);

    private static CageValue Between(Dictionary<(double U, double V), CageValue> controls, bool column, double line, double station)
    {
        var low = double.NegativeInfinity;
        var high = double.PositiveInfinity;
        var before = default(CageValue);
        var after = default(CageValue);
        foreach (var ((u, v), value) in controls)
        {
            var key = column ? u : v;
            if (key != line)
                continue;
            var at = column ? v : u;
            if (at <= station && at > low)
                (low, before) = (at, value);
            if (at >= station && at < high)
                (high, after) = (at, value);
        }
        if (!(double.IsFinite(low) && double.IsFinite(high)))
            throw new ArgumentException("The selected side has no bracketing controls.");
        return high > low ? InterpolateCage(before, after, (station - low) / (high - low)) : before;
    }

    private TSplineSurface3d RebuildCage(Mesh mesh, Dictionary<(double U, double V), CageValue> controls)
    {
        // Edits submit unit segments to the mesh reader. The public constructor
        // charges maximal input runs instead, so check before coalescing here.
        var segments = 0;
        foreach (var run in mesh.Runs)
            segments += run.To - run.From;
        if (segments > MaxGridPoints)
            throw new NotSupportedException("The edited mesh exceeds the unit segment budget.");

        var points = new Point3d[mesh.Anchors.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var anchor = mesh.Anchors[i];
            if (!controls.TryGetValue((mesh.U[anchor % mesh.Nu], mesh.V[anchor / mesh.Nu]), out var entry))
                throw new ArgumentException("This edit would leave a mesh vertex without a control.");
            points[i] = entry.Point;
            weights[i] = entry.Weight;
        }
        return new(DegreeU, DegreeV, mesh, WeightControlNet(mesh, points, weights));
    }
}
