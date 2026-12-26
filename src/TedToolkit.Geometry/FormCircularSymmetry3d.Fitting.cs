// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/cage_symmetry/pairing.rs for a circular map on quads.

namespace TedToolkit.Geometry;

public sealed partial class FormCircularSymmetry3d
{
    private const double OnAxis = 1e-9;

    private enum Fit { Found, Layout, Positions, Limit }

    // The diagnostic survey shares one smaller allowance across all sector counts.
    private sealed class SearchBudget(int remaining)
    {
        internal bool Exhausted => remaining < 0;

        internal bool Spend(int units)
        {
            if (remaining >= 0)
                remaining -= units;
            return remaining >= 0;
        }
    }

    // A proposed face image decides the images of its neighbours across
    // their common edges. Keep committed links while unwinding each trial.
    private sealed class Links(int size)
    {
        internal readonly int[] Images = Enumerable.Repeat(-1, size).ToArray();
        internal readonly int[] Sources = Enumerable.Repeat(-1, size).ToArray();
        internal readonly List<int> Added = [];

        internal bool Link(int from, int to)
        {
            if (Images[from] >= 0 || Sources[to] >= 0)
                return Images[from] == to;
            Images[from] = to;
            Sources[to] = from;
            Added.Add(from);
            return true;
        }

        internal (int From, int To)[] Save() => Added.Select(id => (id, Images[id])).ToArray();

        internal void Undo()
        {
            foreach (var from in Added)
            {
                Sources[Images[from]] = -1;
                Images[from] = -1;
            }
            Added.Clear();
        }

        internal void Keep((int From, int To)[] saved)
        {
            foreach (var (from, to) in saved)
            {
                Images[from] = to;
                Sources[to] = from;
            }
        }
    }

    private sealed record Trial((int From, int To)[] Controls, (int From, int To)[] Faces, int Misses, double Total);

    // Integer topology and the two possible axis centres do not depend on the sector count.
    private sealed class Layout
    {
        internal readonly Point3d[] Controls;
        internal readonly CageQuad[] Faces;
        internal readonly Dictionary<(int, int), (int Face, int Corner)> Edges = [];
        internal readonly int[][] Neighbours;
        internal readonly Point3d[] Centres;
        internal readonly Vector3d[] Arms;
        internal readonly int[] Component;
        internal readonly CageQuad[] Degrees;
        internal readonly List<int[]> Shells = [];
        internal readonly Bearings Main;
        internal readonly Bearings Central;

        internal Layout(FormControlCage3d cage, FormCircularSymmetry3d turn)
        {
            Controls = cage.Controls.ToArray();
            Faces = cage.Faces.ToArray();
            var valence = new int[Controls.Length];
            var joined = new SortedSet<int>[Controls.Length];
            for (var i = 0; i < joined.Length; i++)
                joined[i] = [];
            Centres = new Point3d[Faces.Length];
            Arms = new Vector3d[Faces.Length];
            Component = new int[Faces.Length];
            Degrees = new CageQuad[Faces.Length];
            for (var f = 0; f < Faces.Length; f++)
            {
                var face = Faces[f];
                var sum = new Vector3d();
                for (var corner = 0; corner < 4; corner++)
                {
                    var a = face[corner];
                    var b = face[(corner + 1) % 4];
                    Edges.Add((a, b), (f, corner));
                    joined[a].Add(b);
                    joined[b].Add(a);
                    valence[a]++;
                    sum = sum.Add(Controls[a].OffsetFrom(default));
                }
                Centres[f] = sum.Divide(4).AsPoint();
            }
            Neighbours = Array.ConvertAll(joined, ring => ring.ToArray());
            Span<int> counts = stackalloc int[4];
            for (var f = 0; f < Faces.Length; f++)
            {
                for (var i = 0; i < 4; i++)
                    counts[i] = valence[Faces[f][i]];
                counts.Sort();
                Degrees[f] = new(counts[0], counts[1], counts[2], counts[3]);
            }

            var seen = new bool[Faces.Length];
            var open = new Stack<int>();
            for (var first = 0; first < Faces.Length; first++)
            {
                if (seen[first])
                    continue;
                var shell = new List<int>();
                var sum = new Vector3d();
                open.Push(first);
                while (open.TryPop(out var id))
                {
                    if (seen[id])
                        continue;
                    seen[id] = true;
                    shell.Add(id);
                    sum = sum.Add(Centres[id].OffsetFrom(default));
                    var face = Faces[id];
                    for (var i = 0; i < 4; i++)
                        if (Edges.TryGetValue((face[(i + 1) % 4], face[i]), out var other))
                            open.Push(other.Face);
                }
                var middle = sum.Divide(shell.Count).AsPoint();
                foreach (var face in shell)
                {
                    Component[face] = Shells.Count;
                    Arms[face] = Centres[face].OffsetFrom(middle);
                }
                Shells.Add(shell.ToArray());
            }

            var total = new Vector3d();
            foreach (var control in Controls)
                total = total.Add(control.OffsetFrom(default));
            var center = total.Divide(Controls.Length).AsPoint();
            var beside = center.Along(turn.Direction, -turn.Direction.Dot(center.OffsetFrom(default)));
            Main = new(turn, turn.Point, Controls);
            Central = new(turn, beside, Controls);
        }
    }

    private sealed class Bearings
    {
        internal readonly (double Angle, double Radius)[] Places;
        internal readonly double AverageRadius;

        internal Bearings(FormCircularSymmetry3d axis, Point3d origin, Point3d[] controls)
        {
            Places = new (double, double)[controls.Length];
            var sum = 0d;
            for (var i = 0; i < controls.Length; i++)
            {
                var radius = Distance(controls[i], axis.Foot(controls[i], origin));
                Places[i] = (axis.Angle(controls[i], origin), radius);
                sum += radius;
            }
            AverageRadius = sum / controls.Length;
        }
    }

    private sealed class Search
    {
        private readonly Layout _layout;
        private readonly FormCircularSymmetry3d _axis;
        private readonly SearchBudget _work;
        private readonly Point3d[] _turned;
        private readonly Links _controls;
        private readonly Links _faces;
        private readonly Queue<(int Face, int Image, int Offset)> _queue = new();
        private readonly int[] _seen;
        private int _visit;
        private int _misses;
        private double _total;

        internal Search(Layout layout, FormCircularSymmetry3d axis, SearchBudget work)
        {
            _layout = layout;
            _axis = axis;
            _work = work;
            _turned = Array.ConvertAll(layout.Controls, point => axis.Turn(point, 1));
            _controls = new(layout.Controls.Length);
            _faces = new(layout.Faces.Length);
            _seen = new int[layout.Controls.Length];
        }

        internal Fit Pair()
        {
            foreach (var shell in _layout.Shells)
            {
                var trial = Best(shell, out var elsewhere);
                if (_work.Exhausted)
                    return Fit.Limit;
                if (trial is null)
                    return elsewhere ? Fit.Positions : Fit.Layout;
                _controls.Keep(trial.Controls);
                _faces.Keep(trial.Faces);
            }
            if (_controls.Images.Contains(-1))
                return Fit.Layout;
            _controls.Images.CopyTo(_axis._partners, 0);
            _faces.Images.CopyTo(_axis._faceImages, 0);
            return Fit.Found;
        }

        private Trial? Best(int[] shell, out bool elsewhere)
        {
            elsewhere = false;
            // First choose the rarest sorted corner degrees, breaking ties
            // lexicographically. Only its closest and farthest faces seed a trial.
            var rare = shell.GroupBy(id => _layout.Degrees[id])
                .OrderBy(group => group.Count()).ThenBy(group => group.Key.A).ThenBy(group => group.Key.B)
                .ThenBy(group => group.Key.C).ThenBy(group => group.Key.D).First();
            var seeds = rare.OrderBy(id => Distance(_layout.Centres[id], _axis.Foot(_layout.Centres[id], _axis.Point)))
                .ThenBy(id => id).ToArray();
            Trial? best = null;
            foreach (var face in seeds.Length == 1 ? seeds : new[] { seeds[0], seeds[^1] })
            {
                if (!_work.Spend(_layout.Faces.Length))
                    return null;
                foreach (var image in Images(face))
                    for (var offset = 0; offset < 4; offset++)
                    {
                        _misses = 0;
                        _total = 0;
                        if (Grow(face, image, offset, best?.Misses ?? int.MaxValue) &&
                            (best is null || _misses < best.Misses || _misses == best.Misses && _total < best.Total))
                        {
                            var around = Winds();
                            elsewhere |= around == false;
                            if (around == true)
                                best = new(_controls.Save(), _faces.Save(), _misses, _total);
                        }
                        if (!_work.Spend(_controls.Added.Count + _faces.Added.Count))
                            return null;
                        _controls.Undo();
                        _faces.Undo();
                    }
            }
            return best;
        }

        private IEnumerable<int> Images(int face)
        {
            // Rank relative to each shell's own centre, so a translated piece
            // can still find its repeat. Each shell contributes at most eight.
            var arm = _axis.TurnVector(_layout.Arms[face], 1);
            var candidates = new List<(double Distance, int Face)>();
            for (var i = 0; i < _layout.Faces.Length; i++)
                if (_faces.Sources[i] < 0 && _layout.Degrees[i] == _layout.Degrees[face])
                    candidates.Add((Math.Sqrt(_layout.Arms[i].Subtract(arm).LengthSquared), i));
            candidates.Sort();
            var tried = new Dictionary<int, int>();
            foreach (var (_, id) in candidates)
            {
                var piece = _layout.Component[id];
                var count = tried.GetValueOrDefault(piece);
                if (count >= 8)
                    continue;
                tried[piece] = count + 1;
                yield return id;
            }
        }

        private bool Grow(int first, int target, int alignment, int limit)
        {
            _queue.Clear();
            _queue.Enqueue((first, target, alignment));
            while (_queue.TryDequeue(out var trial))
            {
                var (face, image, offset) = trial;
                if (_faces.Images[face] == image)
                    continue;
                if (!_faces.Link(face, image) || !_work.Spend(8))
                    return false;
                var source = _layout.Faces[face];
                var destination = _layout.Faces[image];
                for (var i = 0; i < 4; i++)
                {
                    var from = source[i];
                    var to = destination[(offset + i) % 4];
                    if (_controls.Images[from] == to)
                        continue;
                    if (!_controls.Link(from, to))
                        return false;
                    var miss = Distance(_turned[from], _layout.Controls[to]);
                    _total += miss;
                    if (miss > .01 && ++_misses > limit)
                        return false;
                }
                for (var i = 0; i < 4; i++)
                {
                    var a = source[i];
                    var b = source[(i + 1) % 4];
                    var hasSource = _layout.Edges.TryGetValue((b, a), out var next);
                    var hasTarget = _layout.Edges.TryGetValue((_controls.Images[b], _controls.Images[a]), out var onto);
                    if (hasSource != hasTarget)
                        return false;
                    if (hasSource)
                        _queue.Enqueue((next.Face, onto.Face, (onto.Corner + 4 - next.Corner) % 4));
                }
            }
            return true;
        }

        // A partial chain can still be completed by another shell. A closed
        // orbit has one or exactly Sectors controls, and must wind only once.
        private bool? Winds()
        {
            var order = _axis.Sectors;
            var chains = new List<int[]>();
            _visit++;
            var turns = false;
            foreach (var start in _controls.Added)
            {
                if (_seen[start] == _visit)
                    continue;
                var first = start;
                for (var i = 0; i < order; i++)
                {
                    var previous = _controls.Sources[first];
                    if (previous < 0 || previous == start)
                        break;
                    first = previous;
                }
                var ids = new List<int>(order + 1) { first };
                var next = _controls.Images[first];
                while (next >= 0 && next != first && ids.Count <= order)
                {
                    ids.Add(next);
                    next = _controls.Images[next];
                }
                var closed = next == first;
                if (ids.Count > order || closed && ids.Count != 1 && ids.Count != order)
                    return null;
                turns |= ids.Count > 1;
                foreach (var id in ids)
                    _seen[id] = _visit;
                if (closed)
                    ids.Add(first);
                chains.Add(ids.ToArray());
            }
            var around = Covers(chains, _layout.Main) || Covers(chains, _layout.Central);
            return around || turns ? around : null;
        }

        private bool Covers(List<int[]> chains, Bearings about)
        {
            var step = Math.Tau / _axis.Sectors;
            double total = 0, once = 0, links = 0, misplaced = 0;
            foreach (var chain in chains)
            {
                var (angle, radius) = about.Places[chain[0]];
                if (chain.Length == 2 && chain[0] == chain[1])
                {
                    total += _axis.Sectors * Math.Min(radius, about.AverageRadius);
                    continue;
                }
                var weight = radius;
                var turn = 0d;
                var opposite = true;
                for (var i = 1; i < chain.Length; i++)
                {
                    var (nextAngle, nextRadius) = about.Places[chain[i]];
                    var gap = nextAngle - angle;
                    var arc = Wrap(gap + Math.PI) - Math.PI;
                    turn += arc;
                    opposite &= Math.Abs(arc) > Math.PI / 2 - 1e-9;
                    var reach = Math.Max(radius, nextRadius);
                    links += reach;
                    if (Math.Abs(Wrap(gap) - step) >= .5 * step - 1e-9)
                        misplaced += reach;
                    if (i < _axis.Sectors)
                        weight += nextRadius;
                    (angle, radius) = (nextAngle, nextRadius);
                }
                total += weight;
                if (_axis.Sectors == 2 ? opposite : Math.Abs(turn - (chain.Length - 1) * step) < .5 * step)
                    once += weight;
            }
            return 4 * once >= 3 * total && 2 * misplaced <= links;
        }
    }
}
