// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_cage/smooth.rs and solidcore-ops/src/form_cage.rs::smooth_points.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>How an interior cage point approaches its edge neighbours.</summary>
public enum FormCageSmoothing
{
    /// <summary>Step toward the mean of the neighbours.</summary>
    Smooth,
    /// <summary>Keep only the part of that step tangent to the incident faces.</summary>
    EvenOut,
}

/// <summary>One level of the cage, indexing a common array of control positions.</summary>
/// <param name="Faces">Oriented cycles of at least three control indices, including hidden neighbours.</param>
/// <param name="CreasedEdges">Sharp edges, in either orientation. Edges absent from this level are ignored.</param>
/// <param name="Moving">Controls selected at this level with weights from zero through one.</param>
public readonly record struct FormCageSmoothLevel(ImmutableArray<ImmutableArray<int>> Faces,
    ImmutableArray<CageEdge> CreasedEdges, ImmutableArray<FormControlWeight> Moving);

/// <summary>A control index and the model-space position it reaches after smoothing.</summary>
public readonly record struct FormControlMove(int Index, Point3d Position);

public sealed partial class FormControlCage3d
{
    private const int MaximumSmoothingCorners = 8 * MaximumFaces;

    /// <summary>Steps selected controls of this quad cage toward their neighbours, holding corners fixed.</summary>
    /// <param name="moving">Distinct selected indices with weights from zero through one.</param>
    /// <param name="mode">The rule for interior steps.</param>
    /// <param name="strength">The fraction of a full step, above zero and at most one.</param>
    /// <param name="iterations">The number of simultaneous steps, from one through 100.</param>
    /// <param name="moved">New positions by increasing index for moves exceeding 1e-9, empty on refusal.</param>
    /// <param name="creasedEdges">Edges to treat as sharp in addition to the rim.</param>
    /// <returns>Whether the input, work and final coordinates fit the editable cage budgets.</returns>
    public bool TrySmoothControls(ReadOnlySpan<FormControlWeight> moving, FormCageSmoothing mode, double strength,
        int iterations, out FormControlMove[] moved, ReadOnlySpan<CageEdge> creasedEdges = default)
    {
        moved = [];
        if (moving.Length > _controls.Length || creasedEdges.Length > MaximumSmoothingCorners)
            return false;
        var faces = ImmutableArray.CreateBuilder<ImmutableArray<int>>(_faces.Length);
        foreach (var face in _faces)
            faces.Add([face.A, face.B, face.C, face.D]);
        return TrySmoothControls(_controls, [new(faces.MoveToImmutable(), [.. creasedEdges], [.. moving])],
            mode, strength, iterations, out moved);
    }

    /// <summary>Relaxes controls on their own levels, reading all levels before publishing a step.</summary>
    /// <param name="points">The shared control positions, including nonmoving neighbours.</param>
    /// <param name="levels">Up to five levels. A control can be selected in at most one level.</param>
    /// <param name="mode">The step for interior controls. A zero area normal holds a control in EvenOut mode.</param>
    /// <param name="strength">The step fraction before applying each control weight, above zero and at most one.</param>
    /// <param name="iterations">Number of simultaneous steps, from one through 100.</param>
    /// <param name="moved">Only positions more than 1e-9 from the input, ordered by index. Empty on refusal.</param>
    /// <returns>True on success, including a valid selection that moves no controls.</returns>
    /// <remarks>Each level allows 30,000 faces, 240,000 corners and 240,000 creases. Interior steps together
    /// may read up to 100 million neighbours and incident face corners. Sharp runs slide along their original
    /// edges by arc length. Turns above 75 degrees and sharp junctions are fixed.</remarks>
    public static bool TrySmoothControls(ReadOnlySpan<Point3d> points, ReadOnlySpan<FormCageSmoothLevel> levels,
        FormCageSmoothing mode, double strength, int iterations, out FormControlMove[] moved)
    {
        moved = [];
        if (points.Length is 0 or > MaximumControls || levels.Length > 5 ||
            mode is not (FormCageSmoothing.Smooth or FormCageSmoothing.EvenOut) ||
            strength is not (> 0 and <= 1) || iterations is < 1 or > 100)
            return false;
        foreach (var point in points)
            if (!IsEditablePoint(point))
                return false;

        var selected = new bool[points.Length];
        var interior = new List<SmoothSite>();
        var runs = new List<SharpRun>();
        long work = 0;
        foreach (var level in levels)
            if (!PrepareSmoothing(points, level, mode, strength, selected, interior, runs, ref work) ||
                work * iterations > 100_000_000)
                return false;

        var current = points.ToArray();
        var next = new Point3d[interior.Count];
        for (var step = 0; step < iterations; step++)
        {
            for (var i = 0; i < interior.Count; i++)
                next[i] = interior[i].Step(current, mode);
            foreach (var run in runs)
                run.Slide(current);
            for (var i = 0; i < interior.Count; i++)
                current[interior[i].Index] = next[i];
        }

        var result = new List<FormControlMove>();
        for (var i = 0; i < current.Length; i++)
        {
            if (!IsEditablePoint(current[i]))
                return false;
            if (selected[i] && Math.Sqrt(current[i].OffsetFrom(points[i]).LengthSquared) > 1e-9)
                result.Add(new(i, current[i]));
        }
        moved = result.ToArray();
        return true;
    }

    private static bool PrepareSmoothing(ReadOnlySpan<Point3d> points, FormCageSmoothLevel level,
        FormCageSmoothing mode, double strength, bool[] selected, List<SmoothSite> interior, List<SharpRun> runs,
        ref long work)
    {
        if (level.Faces.IsDefault || level.CreasedEdges.IsDefault || level.Moving.IsDefault ||
            level.Faces.Length > MaximumFaces || level.CreasedEdges.Length > MaximumSmoothingCorners ||
            level.Moving.Length > points.Length)
            return false;
        var sites = new SortedDictionary<int, SmoothSite>();
        foreach (var (id, weight) in level.Moving)
        {
            if (weight is not (>= 0 and <= 1) || (uint)id >= (uint)points.Length || selected[id])
                return false;
            selected[id] = true;
            sites.Add(id, new(id, strength * weight));
        }

        // Count uses on unordered edges. Lexicographic order gives each site
        // the same neighbour summation order for either edge direction.
        var uses = new SortedDictionary<(int Start, int End), int>();
        var corners = 0;
        foreach (var face in level.Faces)
        {
            if (face.IsDefault || face.Length < 3 || face.Length > MaximumSmoothingCorners - corners)
                return false;
            corners += face.Length;
            var previous = face[^1];
            foreach (var id in face)
            {
                if (id == previous || (uint)id >= (uint)points.Length)
                    return false;
                var edge = new CageEdge(previous, id).Key;
                uses[edge] = uses.GetValueOrDefault(edge) + 1;
                previous = id;
            }
        }
        var creased = new HashSet<(int, int)>();
        foreach (var edge in level.CreasedEdges)
            creased.Add(edge.Key);
        foreach (var (edge, count) in uses)
        {
            var sharp = count != 2 || creased.Contains(edge);
            if (sites.TryGetValue(edge.Start, out var first))
                first.Connect(edge.End, sharp);
            if (sites.TryGetValue(edge.End, out var second))
                second.Connect(edge.Start, sharp);
        }
        if (mode == FormCageSmoothing.EvenOut)
            foreach (var face in level.Faces)
                foreach (var id in face)
                    if (sites.TryGetValue(id, out var site))
                        site.Incidents.Add(face);

        var sliding = new SortedDictionary<int, SmoothSite>();
        foreach (var (id, site) in sites)
        {
            if (site.Ring.Count == 0)
                continue;
            if (site.Sharp.Count == 0)
            {
                work += site.Ring.Count;
                foreach (var face in site.Incidents)
                    work += face.Length;
                interior.Add(site);
            }
            else if (site.Sharp.Count == 2 && site.Ring.Count > 2)
            {
                var incoming = points[id].OffsetFrom(points[site.Sharp[0]]);
                var outgoing = points[site.Sharp[1]].OffsetFrom(points[id]);
                if (incoming.Dot(outgoing) >= .25881904510252074 * Math.Sqrt(incoming.LengthSquared) *
                    Math.Sqrt(outgoing.LengthSquared))
                    sliding.Add(id, site);
            }
        }
        AddSharpRuns(points, sliding, runs);
        return true;
    }

    private sealed class SmoothSite(int index, double reach)
    {
        internal int Index { get; } = index;
        internal double Reach { get; } = reach;
        internal List<int> Ring { get; } = [];
        internal List<int> Sharp { get; } = [];
        internal List<ImmutableArray<int>> Incidents { get; } = [];

        internal void Connect(int other, bool sharp)
        {
            Ring.Add(other);
            if (sharp)
                Sharp.Add(other);
        }

        internal Point3d Step(Point3d[] current, FormCageSmoothing mode)
        {
            var here = current[Index];
            var sum = new Vector3d();
            foreach (var neighbour in Ring)
                sum = sum.Add(current[neighbour].OffsetFrom(default));
            var step = sum.Divide(Ring.Count).Subtract(here.OffsetFrom(default));
            if (mode == FormCageSmoothing.EvenOut)
            {
                // Sum every edge cross product about the current site in face order.
                var area = new Vector3d();
                foreach (var face in Incidents)
                    for (var i = 0; i < face.Length; i++)
                        area = area.Add(current[face[i]].OffsetFrom(here).Cross(current[face[(i + 1) % face.Length]].OffsetFrom(here)));
                var length = Math.Sqrt(area.LengthSquared);
                if (!(double.IsFinite(length) && length > MinimumDirectionLength))
                    return here;
                var normal = area.Divide(length);
                step = step.Subtract(normal.Scale(step.Dot(normal)));
            }
            return here.Along(step, Reach);
        }
    }

    private static void AddSharpRuns(ReadOnlySpan<Point3d> points, SortedDictionary<int, SmoothSite> sliding, List<SharpRun> runs)
    {
        // Visit anchored stretches first, then untouched cycles in index order.
        var placed = new HashSet<int>();
        foreach (var (id, site) in sliding)
            foreach (var stop in site.Sharp)
                if (!sliding.ContainsKey(stop) && !placed.Contains(id))
                    runs.Add(new(points, sliding, placed, stop, id));
        foreach (var id in sliding.Keys)
            if (!placed.Contains(id))
                runs.Add(new(points, sliding, placed, null, id));
    }

    private sealed class SharpRun
    {
        private readonly int[] _ids;
        private readonly double[] _reach;
        private readonly double[] _distances;
        private readonly Point3d[] _line;
        private readonly bool _closed;
        private double[] _along;
        private double[] _next;

        internal SharpRun(ReadOnlySpan<Point3d> points, SortedDictionary<int, SmoothSite> sliding, HashSet<int> placed,
            int? stop, int first)
        {
            var ids = new List<int>();
            if (stop.HasValue)
                ids.Add(stop.Value);
            var from = stop;
            var id = first;
            while (sliding.TryGetValue(id, out var site) && placed.Add(id))
            {
                ids.Add(id);
                (from, id) = (id, from == site.Sharp[0] ? site.Sharp[1] : site.Sharp[0]);
            }
            ids.Add(id);
            _closed = stop is null;
            _line = new Point3d[ids.Count];
            _distances = new double[ids.Count];
            for (var i = 0; i < ids.Count; i++)
            {
                _line[i] = points[ids[i]];
                if (i > 0)
                    _distances[i] = _distances[i - 1] + Math.Sqrt(_line[i].OffsetFrom(_line[i - 1]).LengthSquared);
            }
            if (_closed)
                ids.RemoveAt(ids.Count - 1);
            _ids = ids.ToArray();
            _along = _distances[..ids.Count];
            _next = new double[ids.Count];
            _reach = new double[ids.Count];
            for (var i = 0; i < ids.Count; i++)
                if (sliding.TryGetValue(ids[i], out var point))
                    _reach[i] = point.Reach;
        }

        internal void Slide(Point3d[] result)
        {
            var length = _distances[^1];
            for (var i = 0; i < _ids.Length; i++)
            {
                var before = i == 0 ? _along[^1] - length : _along[i - 1];
                var after = i == _ids.Length - 1 ? _along[0] + length : _along[i + 1];
                var along = _along[i] + _reach[i] * ((before + after) / 2 - _along[i]);
                _next[i] = along;
                if (_reach[i] > 0)
                    result[_ids[i]] = Place(along);
            }
            (_along, _next) = (_next, _along);
        }

        private Point3d Place(double along)
        {
            if (_closed)
            {
                var period = Math.Max(_distances[^1], Math.ScaleB(1d, -1022));
                along %= period;
                if (along < 0)
                    along += period;
            }
            // Upper bound skips coincident neighbours without dividing by zero.
            var low = 0;
            var high = _distances.Length;
            while (low < high)
            {
                var middle = (low + high) / 2;
                if (_distances[middle] <= along)
                    low = middle + 1;
                else
                    high = middle;
            }
            var from = Math.Max(0, low - 1);
            if (low == _line.Length)
                return _line[from];
            var fraction = (along - _distances[from]) / (_distances[low] - _distances[from]);
            return _line[from].Along(_line[low].OffsetFrom(_line[from]), fraction);
        }
    }
}
