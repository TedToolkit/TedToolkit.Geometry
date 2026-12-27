// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/matching.rs::{quadratic_extension,evaluated_vertices},
// form_match.rs::quadratic_extension and engine/src/forms_prototype.rs::set_surface_unconstrained.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    /// <summary>Evaluates the original limit stations of an outer G2 Match opening.</summary>
    /// <param name="levels">Preview refinements before reading the limit, from zero through four.</param>
    /// <param name="points">One point per authored control in index order, empty on refusal.</param>
    /// <param name="creases">Distinct sharpness assignments on authored edges.</param>
    /// <param name="cornerSharpness">One sharpness per authored control or empty for smooth corners.</param>
    /// <returns>Whether the loop and its evaluator satisfy the Match topology and preview limits.</returns>
    /// <remarks>Use this after resolving an order-two match on the sole free rim of a quad cage.
    /// The rim has at most 64 controls. A permanent corner on it keeps the ordinary open stencil.
    /// Otherwise each rim point needs exactly one station in each of the next two inward rows.</remarks>
    public bool TryReadG2LimitPoints(int levels, out Point3d[] points,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        points = [];
        if (!TryPrepareG2Evaluator(levels, creases, cornerSharpness, out var net, out _, out var corners) ||
            !net.TryReadSurface(net._controls, levels, creases, corners, out var displayed))
            return false;
        points = displayed.Length == _controls.Length ? displayed : displayed[.._controls.Length];
        return true;
    }

    /// <summary>Fits a step of limit smoothing on a base cage with a single order-two matched opening.</summary>
    /// <param name="vertices">Distinct editable indices. Empty selects all face controls.</param>
    /// <param name="previewLevels">Number of refinements before limit evaluation, from zero through four.</param>
    /// <param name="fitted">Absolute positions of the changed controls in increasing index order, empty on refusal.</param>
    /// <param name="weights">One weight from zero through one per pick, defaulting to unit weights.</param>
    /// <param name="mode">Full or tangential motion at interior stations.</param>
    /// <param name="strength">Fraction of a weighted step, above zero through one.</param>
    /// <param name="iterations">Number of simultaneous steps from one through 100.</param>
    /// <param name="frozen">Distinct held controls removed from the targets after smoothing.</param>
    /// <param name="creases">Distinct authored edge creases.</param>
    /// <param name="cornerSharpness">One sharpness per authored control or empty for smooth corners.</param>
    /// <returns>Whether the smoothing proposals can be reached by editable controls within the solve budget.</returns>
    /// <remarks>Supply an ordinary, unpaired quad cage. Smoothing uses the original edges.
    /// Only evaluation and its response columns see the continuation beyond the matched boundary.</remarks>
    public bool TryFitG2SmoothSelection(ReadOnlySpan<int> vertices, int previewLevels, out FormControlMove[] fitted,
        ImmutableArray<double> weights = default, FormCageSmoothing mode = FormCageSmoothing.Smooth,
        double strength = .5, int iterations = 1, ReadOnlySpan<int> frozen = default,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default)
    {
        fitted = [];
        if (vertices.Length > _controls.Length || frozen.Length > _controls.Length ||
            !TryPrepareG2Evaluator(previewLevels, creases, cornerSharpness, out var net, out var rows, out var corners))
            return false;
        if (rows.Length == 0)
            return TryFitSmoothSelection(vertices, previewLevels, true, out fitted, weights, mode, strength, iterations,
                frozen: frozen, creases: creases, cornerSharpness: cornerSharpness);
        if (!net.TryReadSurface(net._controls, previewLevels, creases, corners, out var displayed))
            return false;

        var held = new HashSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)_controls.Length || !held.Add(id))
                return false;
        var view = new FormControlCage3d(displayed[.._controls.Length], _faces);
        var pinned = new List<int>();
        for (var i = 0; i < cornerSharpness.Length; i++)
            if (cornerSharpness[i] > 0)
                pinned.Add(i);
        var sharp = new List<CageEdge>();
        foreach (var crease in creases)
            if (crease.Sharpness > 0)
                sharp.Add(crease.Vertices);
        if (!view.TrySmoothSelection(vertices, out var proposed, weights, mode, strength, iterations,
                fixedBoundary: pinned.ToArray(), creasedEdges: sharp.ToArray()))
            return false;

        var targets = Array.FindAll(proposed, p => !held.Contains(p.Index));
        var count = targets.Length;
        // The response budget counts authored face samples. The evaluator
        // separately pays for the extra faces and controls at each level.
        if (!WithinResponseBudget(previewLevels, count))
            return false;
        var response = new double[count][];
        var rhs = new Vector3d[count];
        for (var row = 0; row < count; row++)
        {
            response[row] = new double[count];
            var target = targets[row];
            rhs[row] = target.Position.OffsetFrom(displayed[target.Index]);
        }

        // Basis vectors are authored before extension. Leaving a ghost row
        // fixed would lose the +3, -3 and +1 contributions to this column.
        var unit = new Point3d[net._controls.Length];
        for (var column = 0; column < count; column++)
        {
            var index = targets[column].Index;
            unit[index] = new(1, 0, 0);
            ExtendMatchedRows(unit, rows);
            if (!net.TryReadSurface(unit, previewLevels, creases, corners, out var limits))
                return false;
            for (var row = 0; row < count; row++)
                response[row][column] = limits[targets[row].Index].X;
            unit[index] = default;
        }
        if (!TrySolveResponse(response, rhs, out var displacement))
            return false;
        var moves = new FormControlMove[count];
        var candidate = new Point3d[net._controls.Length];
        _controls.CopyTo(candidate, 0);
        for (var i = 0; i < count; i++)
        {
            var index = targets[i].Index;
            var value = _controls[index].Along(displacement[i], 1);
            if (!(Math.Sqrt(value.OffsetFrom(default).LengthSquared) <= MaximumEditableCoordinate))
                return false;
            candidate[index] = value;
            moves[i] = new(index, value);
        }
        ExtendMatchedRows(candidate, rows);
        foreach (var point in candidate.AsSpan(_controls.Length))
            if (!IsEditablePoint(point))
                return false;
        fitted = moves;
        return true;
    }

    private readonly record struct MatchRow(int Rim, int Inner, int Second);

    private static void ExtendMatchedRows(Point3d[] points, MatchRow[] rows)
    {
        var start = points.Length - rows.Length;
        for (var i = 0; i < rows.Length; i++)
        {
            var (v, first, second) = rows[i];
            var a = points[v];
            var b = points[first];
            var c = points[second];
            points[start + i] = new(3 * a.X - 3 * b.X + c.X, 3 * a.Y - 3 * b.Y + c.Y, 3 * a.Z - 3 * b.Z + c.Z);
        }
    }

    private bool TryPrepareG2Evaluator(int levels, ReadOnlySpan<SubdivisionCrease> creases,
        ReadOnlySpan<double> cornerSharpness, out FormControlCage3d net, out MatchRow[] rows, out double[] corners)
    {
        net = this;
        rows = [];
        corners = [];
        if (!WithinResponseBudget(levels, 1) || !cornerSharpness.IsEmpty && cornerSharpness.Length != _controls.Length)
            return false;
        foreach (var point in _controls)
            if (!IsEditablePoint(point))
                return false;
        foreach (var value in cornerSharpness)
            if (value is not (>= 0 and <= 10))
                return false;

        var cycles = new ImmutableArray<int>[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            cycles[i] = [face.A, face.B, face.C, face.D];
        }
        var edges = CatmullClarkSubdivision3d.IndexLevelEdges(_controls.Length, cycles);
        if (edges is null || !ValidLevelCreases(creases, edges))
            return false;

        // Topology has already checked opposite windings. Cancel interior
        // half-edges and walk the remaining cycle from its smallest index.
        var boundary = new HashSet<(int Start, int End)>();
        foreach (var face in _faces)
            for (var i = 0; i < 4; i++)
            {
                var a = face[i];
                var b = face[(i + 1) % 4];
                if (!boundary.Remove((b, a)))
                    boundary.Add((a, b));
            }
        if (boundary.Count is < 4 or > 64)
            return false;
        var next = new Dictionary<int, int>();
        foreach (var (a, b) in boundary)
            if (!next.TryAdd(a, b))
                return false;
        var ring = new int[next.Count];
        var at = next.Keys.Min();
        for (var i = 0; i < ring.Length; i++)
        {
            ring[i] = at;
            if (!next.Remove(at, out at))
                return false;
        }
        if (at != ring[0])
            return false;
        corners = cornerSharpness.ToArray();
        foreach (var id in ring)
            if (corners.Length != 0 && corners[id] >= 10)
                return true;

        var start = _controls.Length;
        if (start + ring.Length > MaximumControls || _faces.Length + ring.Length > MaximumFaces ||
            (_faces.Length + ring.Length) * (1 << (2 * levels)) > MaximumFaces)
            return false;

        var incident = new List<int>?[start];
        foreach (var (a, b) in edges.Keys)
        {
            (incident[a] ??= []).Add(b);
            (incident[b] ??= []).Add(a);
        }
        var excluded = ring.ToHashSet();
        var inner = new int[ring.Length];
        for (var i = 0; i < inner.Length; i++)
            if (!OneInward(incident[ring[i]], excluded, out inner[i]))
                return false;
        excluded.UnionWith(inner);
        rows = new MatchRow[ring.Length];
        var faces = new CageQuad[_faces.Length + ring.Length];
        _faces.CopyTo(faces, 0);
        for (var i = 0; i < ring.Length; i++)
        {
            if (!OneInward(incident[inner[i]], excluded, out var second))
                return false;
            rows[i] = new(ring[i], inner[i], second);
            var following = (i + 1) % ring.Length;
            faces[_faces.Length + i] = new(ring[following], ring[i], start + i, start + following);
        }
        var extended = new Point3d[start + ring.Length];
        _controls.CopyTo(extended, 0);
        ExtendMatchedRows(extended, rows);
        foreach (var point in extended.AsSpan(start))
            if (!IsEditablePoint(point))
                return false;
        if (corners.Length != 0)
            Array.Resize(ref corners, extended.Length);
        net = new(extended, faces);
        return true;
    }

    private static bool OneInward(List<int>? adjacent, HashSet<int> excluded, out int index)
    {
        index = -1;
        if (adjacent is null)
            return false;
        foreach (var id in adjacent)
        {
            if (excluded.Contains(id))
                continue;
            if (index >= 0)
                return false;
            index = id;
        }
        return index >= 0;
    }
}
