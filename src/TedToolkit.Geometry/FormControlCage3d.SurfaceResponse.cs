// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype.rs::{set_surface_unconstrained,surface_inverse,solve_response,solve_full}
// and feature-forms/src/matching.rs::evaluated_vertices.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    /// <summary>Smooths limit points on a single quad net and solves for their new control positions.</summary>
    /// <param name="vertices">Distinct indices. Empty selects all controls in faces.</param>
    /// <param name="levels">Preview refinements before evaluating the limit, from zero through four.</param>
    /// <param name="moves">Control positions in increasing index order. Empty on refusal or when nothing moves.</param>
    /// <param name="weights">Optional weight per selection from zero through one.</param>
    /// <param name="mode">Full or tangential smoothing of interior points.</param>
    /// <param name="strength">Fraction of each weighted step, above zero and at most one.</param>
    /// <param name="iterations">One through 100 simultaneous steps on the surface positions.</param>
    /// <param name="creases">Distinct authored edges. A positive sharpness guides smoothing on this level.</param>
    /// <param name="cornerSharpness">One sharpness per vertex, or empty. Positive values hold a vertex still.</param>
    /// <returns>Whether smoothing moves points and the selected controls can attain those targets.</returns>
    public bool TrySmoothSurfacePoints(ReadOnlySpan<int> vertices, int levels, out FormControlMove[] moves,
        ImmutableArray<double> weights = default, FormCageSmoothing mode = FormCageSmoothing.Smooth,
        double strength = .5, int iterations = 1, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default)
    {
        moves = [];
        if (!WithinResponseBudget(levels, 1) || vertices.Length > _controls.Length ||
            creases.Length > MaximumSmoothingCorners ||
            !TryReadSurface(_controls, levels, creases, cornerSharpness, out var surface))
            return false;

        var pinned = new List<int>();
        for (var i = 0; i < cornerSharpness.Length; i++)
            if (cornerSharpness[i] > 0)
                pinned.Add(i);
        var sharp = new List<CageEdge>();
        foreach (var crease in creases)
            if (crease.Sharpness > 0)
                sharp.Add(crease.Vertices);

        var evaluated = new FormControlCage3d(surface, _faces);
        return evaluated.TrySmoothSelection(vertices, out var targets, weights, mode, strength, iterations,
            fixedBoundary: pinned.ToArray(), creasedEdges: sharp.ToArray()) &&
            TryFitPositions(surface, targets, levels, creases, cornerSharpness, out moves);
    }

    /// <summary>Fits selected limit points of an unconstrained base cage by moving only the corresponding controls.</summary>
    /// <param name="targets">One absolute limit position per distinct index, in solve order.</param>
    /// <param name="levels">Preview refinements before limit evaluation, from zero through four.</param>
    /// <param name="moves">Absolute control positions in target order on success, empty on refusal.</param>
    /// <param name="creases">Optional authored edge sharpnesses.</param>
    /// <param name="cornerSharpness">One sharpness per control, or empty.</param>
    /// <remarks>The selection permits 1 through 256 points and at most four million target-triangle pairs.
    /// Compatible singular systems use the shortest displacement of the selected controls.</remarks>
    public bool TryFitSurfacePoints(ReadOnlySpan<FormControlMove> targets, int levels, out FormControlMove[] moves,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        moves = [];
        return WithinResponseBudget(levels, targets.Length) && creases.Length <= MaximumSmoothingCorners &&
            TryReadSurface(_controls, levels, creases, cornerSharpness, out var surface) &&
            TryFitPositions(surface, targets, levels, creases, cornerSharpness, out moves);
    }

    /// <summary>Builds the control response to independent displacements of selected limit points.</summary>
    /// <param name="indices">One through 256 distinct control indices, in the order used for the fit.</param>
    /// <param name="levels">Preview refinements before evaluating the limit, from zero through four.</param>
    /// <param name="inverse">The selected order and one row per control on success, default on refusal.</param>
    /// <param name="creases">Edge sharpnesses used in the original fit.</param>
    /// <param name="cornerSharpness">One sharpness per control, or empty.</param>
    /// <returns>True if the same base response can realize every selected point's independent motion
    /// within the surface solve budget.</returns>
    /// <remarks>Use with <see cref="FormTargetPull.Lever"/> for repeated corrections on the same
    /// base topology, levels and sharpness. The rows retain the final batch's zero columns so their
    /// length is a multiple of three. Only the columns named by the selection represent points.
    /// A compatible edit of a singular cage may succeed in <see cref="TryFitSurfacePoints"/>
    /// even when the points cannot move independently.</remarks>
    public bool TryGetSurfaceInverse(ReadOnlySpan<int> indices, int levels, out FormPullInverse inverse,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        inverse = default;
        if (!WithinResponseBudget(levels, indices.Length) || creases.Length > MaximumSmoothingCorners ||
            !TryBuildResponse(indices, levels, creases, cornerSharpness, out var matrix))
            return false;

        // surface_inverse sends three unit edits at once through the same
        // rank and residual checks as the original fit, one per coordinate.
        var count = indices.Length;
        var columns = 3 * ((count + 2) / 3);
        var rows = new ImmutableArray<double>.Builder[count];
        for (var i = 0; i < count; i++)
            rows[i] = ImmutableArray.CreateBuilder<double>(columns);
        for (var first = 0; first < count; first += 3)
        {
            var unit = new Vector3d[count];
            unit[first] = new(1, 0, 0);
            if (first + 1 < count)
                unit[first + 1] = new(0, 1, 0);
            if (first + 2 < count)
                unit[first + 2] = new(0, 0, 1);
            if (!TrySolveResponse(matrix, unit, out var shifts))
                return false;
            for (var i = 0; i < count; i++)
            {
                rows[i].Add(shifts[i].X);
                rows[i].Add(shifts[i].Y);
                rows[i].Add(shifts[i].Z);
            }
        }

        inverse = new([.. indices], [.. rows.Select(row => row.MoveToImmutable())]);
        return true;
    }

    private bool WithinResponseBudget(int levels, int count)
    {
        if (levels is < 0 or > 4 || count is < 1 or > 256 || _faces.Length == 0)
            return false;
        var faces = _faces.Length * (1 << (2 * levels));
        return faces <= MaximumFaces && 2L * faces * count <= 4_000_000;
    }

    private bool TryReadSurface(ReadOnlySpan<Point3d> controls, int levels, ReadOnlySpan<SubdivisionCrease> creases,
        ReadOnlySpan<double> corners, out Point3d[] surface)
    {
        surface = [];
        var faces = new ImmutableArray<int>[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            var f = _faces[i];
            faces[i] = [f.A, f.B, f.C, f.D];
        }
        ReadOnlySpan<ImmutableArray<int>> cycles = faces;
        for (var i = 0; i < levels; i++)
        {
            if (!CatmullClarkSubdivision3d.TryRefine(controls, cycles, out var next, creases, corners))
                return false;
            controls = next.Controls.AsSpan();
            cycles = next.Faces.AsSpan();
            creases = next.Creases.AsSpan();
            corners = next.CornerSharpness.AsSpan();
        }
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(controls, cycles, out var limits, creases, corners))
            return false;
        surface = levels == 0 ? limits : limits[.._controls.Length];
        return true;
    }

    private bool TryFitPositions(Point3d[] surface, ReadOnlySpan<FormControlMove> targets, int levels,
        ReadOnlySpan<SubdivisionCrease> creases, ReadOnlySpan<double> corners, out FormControlMove[] moves)
    {
        moves = [];
        if (!WithinResponseBudget(levels, targets.Length))
            return false;

        var count = targets.Length;
        Span<int> order = stackalloc int[count];
        for (var i = 0; i < count; i++)
        {
            if (!targets[i].Position.IsFinite)
                return false;
            order[i] = targets[i].Index;
        }
        if (!TryBuildResponse(order, levels, creases, corners, out var matrix))
            return false;

        var rhs = new Vector3d[count];
        for (var i = 0; i < count; i++)
            rhs[i] = targets[i].Position.OffsetFrom(surface[order[i]]);

        if (!TrySolveResponse(matrix, rhs, out var delta))
            return false;
        var fitted = new FormControlMove[count];
        for (var i = 0; i < count; i++)
        {
            var index = targets[i].Index;
            var point = _controls[index].Along(delta[i], 1);
            if (!point.IsFinite || Math.Sqrt(point.OffsetFrom(default).LengthSquared) > 100_000)
                return false;
            fitted[i] = new(index, point);
        }
        moves = fitted;
        return true;
    }

    private bool TryBuildResponse(ReadOnlySpan<int> indices, int levels, ReadOnlySpan<SubdivisionCrease> creases,
        ReadOnlySpan<double> corners, out double[][] matrix)
    {
        matrix = [];
        var count = indices.Length;
        var selected = new HashSet<int>();
        foreach (var index in indices)
            if ((uint)index >= (uint)_controls.Length || !selected.Add(index))
                return false;
        matrix = new double[count][];
        for (var row = 0; row < count; row++)
            matrix[row] = new double[count];

        // Evaluate unit edits with the same masks and level sequence as the displayed points.
        var basis = new Point3d[_controls.Length];
        for (var column = 0; column < count; column++)
        {
            var index = indices[column];
            basis[index] = new(1, 0, 0);
            if (!TryReadSurface(basis, levels, creases, corners, out var response))
                return false;
            for (var row = 0; row < count; row++)
                matrix[row][column] = response[indices[row]].X;
            basis[index] = default;
        }

        return true;
    }

    // Keep the last maximum on ties, as Rust's max_by does.
    private static int PivotRow(double[][] matrix, int first, int column)
    {
        var pivot = first;
        for (var row = first + 1; row < matrix.Length; row++)
            if (Math.Abs(matrix[row][column]) >= Math.Abs(matrix[pivot][column]))
                pivot = row;
        return pivot;
    }

    private static bool TrySolveResponse(double[][] matrix, Vector3d[] rhs, out Vector3d[] delta)
    {
        var count = rhs.Length;
        var a = Array.ConvertAll(matrix, row => (double[])row.Clone());
        var b = (Vector3d[])rhs.Clone();
        var pivots = new List<int>();
        delta = new Vector3d[count];
        for (var column = 0; column < count; column++)
        {
            var row = pivots.Count;
            var pivot = PivotRow(a, row, column);
            var diagonal = a[pivot][column];
            if (!double.IsFinite(diagonal))
                return false;
            if (Math.Abs(diagonal) < 1e-12)
                continue;

            (a[row], a[pivot]) = (a[pivot], a[row]);
            (b[row], b[pivot]) = (b[pivot], b[row]);
            for (var j = 0; j < count; j++)
                a[row][j] /= diagonal;
            b[row] = b[row].Divide(diagonal);
            for (var i = 0; i < count; i++)
            {
                if (i == row)
                    continue;
                var factor = a[i][column];
                for (var j = 0; j < count; j++)
                    a[i][j] -= factor * a[row][j];
                b[i] = b[i].Subtract(b[row].Scale(factor));
            }
            pivots.Add(column);
        }

        var scale = 1d;
        foreach (var vector in rhs)
            scale = Math.Max(scale, Math.Sqrt(vector.LengthSquared));
        for (var i = pivots.Count; i < count; i++)
            if (Math.Sqrt(b[i].LengthSquared) > 1e-9 * scale)
                return false;
        for (var i = 0; i < pivots.Count; i++)
            delta[pivots[i]] = b[i];
        if (pivots.Count < count && !TryRemoveNullModes(a, pivots, delta))
            return false;

        for (var i = 0; i < count; i++)
        {
            var actual = WeightedSum(matrix[i], delta);
            if (!actual.IsFinite || Math.Sqrt(actual.Subtract(rhs[i]).LengthSquared) > 1e-8 * scale)
                return false;
        }
        return true;
    }

    private static Vector3d WeightedSum(double[] weights, Vector3d[] vectors)
    {
        var result = new Vector3d();
        for (var i = 0; i < weights.Length; i++)
            result = result.Add(vectors[i].Scale(weights[i]));
        return result;
    }

    // A complete cube admits an alternating displacement invisible on its limit surface.
    // Remove the projection onto all such modes to get the minimum-norm compatible edit.
    private static bool TryRemoveNullModes(double[][] reduced, List<int> pivots, Vector3d[] delta)
    {
        var free = new List<double[]>();
        for (var column = 0; column < delta.Length; column++)
        {
            if (pivots.Contains(column))
                continue;
            var mode = new double[delta.Length];
            mode[column] = 1;
            for (var row = 0; row < pivots.Count; row++)
                mode[pivots[row]] = -reduced[row][column];
            free.Add(mode);
        }

        var n = free.Count;
        var gram = new double[n][];
        var projection = new Vector3d[n];
        for (var i = 0; i < n; i++)
        {
            gram[i] = new double[n];
            for (var j = 0; j < n; j++)
                for (var k = 0; k < delta.Length; k++)
                    gram[i][j] += free[i][k] * free[j][k];
            projection[i] = WeightedSum(free[i], delta);
        }
        for (var k = 0; k < n; k++)
        {
            var pivot = PivotRow(gram, k, k);
            (gram[k], gram[pivot]) = (gram[pivot], gram[k]);
            (projection[k], projection[pivot]) = (projection[pivot], projection[k]);
            var diagonal = gram[k][k];
            if (!double.IsFinite(diagonal) || Math.Abs(diagonal) < 1e-12)
                return false;
            for (var i = k + 1; i < n; i++)
            {
                var factor = gram[i][k] / diagonal;
                for (var j = k; j < n; j++)
                    gram[i][j] -= factor * gram[k][j];
                projection[i] = projection[i].Subtract(projection[k].Scale(factor));
            }
        }
        var weights = new Vector3d[n];
        for (var i = n - 1; i >= 0; i--)
        {
            var value = projection[i];
            for (var j = i + 1; j < n; j++)
                value = value.Subtract(weights[j].Scale(gram[i][j]));
            weights[i] = value.Divide(gram[i][i]);
            if (!weights[i].IsFinite)
                return false;
        }
        for (var i = 0; i < n; i++)
            for (var j = 0; j < delta.Length; j++)
                delta[j] = delta[j].Subtract(weights[i].Scale(free[i][j]));
        return true;
    }
}
