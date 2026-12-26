// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_limit.rs::{ControlCage,Links,Cell,Weights} and
// form_subdivision.rs::regular_net. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

// A limit cell is either a regular bicubic patch or the complete local cage of a face.
// A ring vertex outside the central face may have disjoint local fans. Their copies
// share a source index but must be distinct when the ring is refined.
internal sealed class FormLimitCage
{
    private readonly ImmutableArray<int>[] _faces;
    private readonly SubdivisionCrease[] _creases;
    private readonly double[] _corners;
    private readonly List<int>[] _around;
    private readonly Dictionary<(int, int), (int First, int Second, int Slot)> _owners = [];
    private readonly Dictionary<(int, int), double> _sharp = [];

    internal Point3d[] Points { get; }
    internal double Error { get; }
    internal int FaceCount => _faces.Length;

    internal FormLimitCage(FormControlCage3d cage, Point3d[] positions, double error,
        SubdivisionCrease[] creases, double[] corners)
        : this(positions, Cycles(cage), error, creases, corners)
    {
        if (positions.Length != cage.Controls.Length)
            throw new ArgumentException("Every cage control needs a position.", nameof(positions));
    }

    private static ImmutableArray<int>[] Cycles(FormControlCage3d cage)
    {
        var faces = new ImmutableArray<int>[cage.Faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var f = cage.Faces[i];
            faces[i] = [f.A, f.B, f.C, f.D];
        }
        return faces;
    }

    private FormLimitCage(Point3d[] points, ImmutableArray<int>[] faces, double error,
        SubdivisionCrease[] creases, double[] corners)
    {
        if (!(error >= 0 && double.IsFinite(error)) || corners.Length != 0 && corners.Length != points.Length)
            throw new ArgumentException("The limit cage needs a finite error and one sharpness per corner.");
        Points = points;
        Error = error;
        _faces = faces;
        _creases = creases;
        _corners = corners;
        _around = new List<int>[points.Length];
        for (var v = 0; v < points.Length; v++)
        {
            if (!points[v].IsFinite || corners.Length != 0 && !(corners[v] is >= 0 and <= 10))
                throw new ArgumentException("A control or corner sharpness is invalid.");
            _around[v] = [];
        }
        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            for (var j = 0; j < face.Length; j++)
            {
                var v = face[j];
                var w = face[(j + 1) % face.Length];
                if ((uint)v >= points.Length || (uint)w >= points.Length || face.IndexOf(v) != j)
                    throw new ArgumentException("The cage has a missing or repeated face corner.");
                _around[v].Add(i);
                var edge = new CageEdge(v, w).Key;
                if (_owners.TryGetValue(edge, out var pair))
                {
                    if (pair.Second >= 0)
                        throw new ArgumentException("More than two faces share one cage edge.");
                    _owners[edge] = (pair.First, i, pair.Slot);
                }
                else
                    _owners.Add(edge, (i, -1, _owners.Count));
            }
        }
        foreach (var crease in creases)
            if (!(crease.Sharpness is >= 0 and <= 10) || !_owners.ContainsKey(crease.Vertices.Key) ||
                !_sharp.TryAdd(crease.Vertices.Key, crease.Sharpness))
                throw new ArgumentException("A crease needs a distinct cage edge and a sharpness from zero to ten.");
    }

    private static double Gamma(int count) => CertifiedGeometry.Gamma(count);

    internal static double Largest(Point3d[] points)
    {
        var largest = 0d;
        foreach (var p in points)
            largest = Math.Max(largest, p.MaximumMagnitude);
        return largest;
    }

    internal FormLimitCage Moved(Point3d[] points) => new(points, _faces, Error, _creases, _corners);

    internal int[] RingPoints(int[] faces) =>
        faces.SelectMany(face => _faces[face]).SelectMany(v => _around[v]).Distinct()
            .SelectMany(face => _faces[face]).Distinct().Order().ToArray();

    internal IEnumerable<int> Components(int[] faces)
    {
        var left = new SortedSet<int>(faces);
        var pending = new Stack<int>();
        while (left.Count != 0)
        {
            var first = left.Min;
            left.Remove(first);
            pending.Push(first);
            while (pending.TryPop(out var face))
                foreach (var v in _faces[face])
                {
                    var next = Across(face, v, Relative(face, v, 1));
                    if (next >= 0 && left.Remove(next))
                        pending.Push(next);
                }
            yield return first;
        }
    }

    private int Relative(int face, int vertex, int step)
    {
        var polygon = _faces[face];
        return polygon[(polygon.IndexOf(vertex) + step + polygon.Length) % polygon.Length];
    }

    private int Across(int face, int a, int b)
    {
        var pair = _owners[new CageEdge(a, b).Key];
        return pair.First == face ? pair.Second : pair.First;
    }

    // The tensor has U fastest. The central face is traversed A, B, C, D.
    private int[]? RegularNet(int face)
    {
        var corners = _faces[face];
        if (corners.Length != 4)
            return null;
        var net = new int[16];
        int[] center = [5, 6, 10, 9];
        int[] forward = [1, 7, 14, 8];
        int[] backward = [2, 11, 13, 4];
        int[] diagonal = [0, 3, 15, 12];
        var beside = new HashSet<int>();
        for (var i = 0; i < 4; i++)
        {
            var v = corners[i];
            var w = corners[(i + 1) % 4];
            if (_around[v].Count != 4 || _corners.Length > 0 && _corners[v] > 0)
                return null;
            foreach (var f in _around[v])
            {
                var edge = new CageEdge(v, Relative(f, v, 1)).Key;
                if (_faces[f].Length != 4 || _owners[edge].Second < 0 || _sharp.GetValueOrDefault(edge) != 0)
                    return null;
            }
            var other = Across(face, v, w);
            if (other < 0 || Relative(other, w, 1) != v || !beside.Add(other))
                return null;
            net[center[i]] = v;
            net[forward[i]] = Relative(other, v, 1);
            net[backward[i]] = Relative(other, w, -1);
        }
        for (var i = 0; i < 4; i++)
        {
            var v = corners[i];
            var far = _around[v].FirstOrDefault(f => f != face && !beside.Contains(f), -1);
            if (far < 0)
                return null;
            net[diagonal[i]] = Relative(far, v, 2);
        }
        return net;
    }

    private (FormLimitCage Cage, int At, int[] Source) Ring(int face)
    {
        var corners = _faces[face];
        var touching = new SortedSet<int>(corners.SelectMany(v => _around[v]));
        var local = new Dictionary<(int Vertex, int Fan), int>();
        var source = new List<int>();
        var faces = new List<ImmutableArray<int>>();
        var creases = new Dictionary<(int, int), double>();
        var own = -1;
        foreach (var f in touching)
        {
            if (f == face)
                own = faces.Count;
            var vertices = new int[_faces[f].Length];
            for (var i = 0; i < vertices.Length; i++)
            {
                var v = _faces[f][i];
                var key = (v, corners.Contains(v) ? -1 : Fan(v, f));
                if (!local.TryGetValue(key, out var id))
                {
                    id = source.Count;
                    local.Add(key, id);
                    source.Add(v);
                }
                vertices[i] = id;
            }
            for (var i = 0; i < vertices.Length; i++)
            {
                var a = vertices[i];
                var b = vertices[(i + 1) % vertices.Length];
                if (_sharp.TryGetValue(new CageEdge(source[a], source[b]).Key, out var sharpness))
                    creases[new CageEdge(a, b).Key] = sharpness;
            }
            faces.Add([.. vertices]);
        }
        var edges = creases.Select(e => new SubdivisionCrease(new(e.Key.Item1, e.Key.Item2), e.Value)).ToArray();
        double[] sharp = _corners.Length == 0 ? [] : source.Select(id => _corners[id]).ToArray();
        var ring = new FormLimitCage(source.Select(id => Points[id]).ToArray(), [.. faces], Error, edges, sharp);
        return (ring, own, [.. source]);

        int Fan(int v, int start)
        {
            var seen = new HashSet<int> { start };
            var todo = new Stack<int>();
            todo.Push(start);
            while (todo.TryPop(out var f))
            {
                Visit(Across(f, v, Relative(f, v, 1)));
                Visit(Across(f, v, Relative(f, v, -1)));
            }
            return seen.Min();

            void Visit(int other)
            {
                if (touching.Contains(other) && seen.Add(other))
                    todo.Push(other);
            }
        }
    }

    private CatmullClarkRefinement Step(Point3d[] controls)
    {
        if (!CatmullClarkSubdivision3d.TryRefine(controls, _faces, out var next, _creases, _corners))
            throw new ArgumentException("A face ring cannot take a Catmull–Clark step.");
        return next;
    }

    private FormLimitCage Refine()
    {
        var next = Step(Points);
        var rounding = Gamma(512) * 3 * (Largest(Points) + Error);
        return new(next.Controls.ToArray(), next.Faces.ToArray(), Error + rounding,
            next.Creases.ToArray(), next.CornerSharpness.ToArray());
    }

    private Point3d Middle(int face, Point3d[] refined)
    {
        var middle = Points.Length + _owners.Count + face;
        Span<Point3d> radial = stackalloc Point3d[4];
        Span<Point3d> opposite = stackalloc Point3d[4];
        // A face point is smooth even when the parent face meets sharp edges.
        // Its incident edges enter in the order AB, DA, BC, CD.
        var quad = _faces[face];
        for (var i = 0; i < 4; i++)
        {
            var a = quad[i];
            var b = quad[(i + 1) % 4];
            var edge = new CageEdge(a, b).Key;
            var order = i switch { 0 => 0, 3 => 1, _ => i + 1 };
            radial[order] = refined[Points.Length + _owners[edge].Slot];
            opposite[i] = refined[a];
        }
        if (!CatmullClarkSubdivision3d.TryGetSmoothLimit(refined[middle], radial, opposite, out var limit))
            throw new ArithmeticException("The smooth middle of a limit cell could not be resolved.");
        return limit;
    }

    internal FormLimitCell Cell(int face)
    {
        if ((uint)face >= _faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        return Create(face, face, string.Empty);
    }

    private FormLimitCell Create(int face, int original, string path)
    {
        if (RegularNet(face) is not { } net)
        {
            var (ring, index, _) = Ring(face);
            return new(original, path, ring.Points, Error, ring, index);
        }
        // The public regular patch helper expects V-fast input. Transpose the net into
        // its chart, then put the result back in the U-fast order of the cuts.
        var controls = new Point3d[16];
        for (var i = 0; i < 16; i++)
            controls[Turn(i)] = Points[net[i]];
        if (!CatmullClarkSubdivision3d.TryCreateRegularBezierPatch(controls, out var patch))
            throw new ArithmeticException("The regular limit controls are not representable.");
        var hull = new Point3d[16];
        for (var i = 0; i < 16; i++)
            hull[i] = patch.ControlPoints[Turn(i)];
        return new(original, path, hull, Error + Gamma(24) * (Largest(controls) + Error));

        static int Turn(int i) => 4 * (i % 4) + i / 4;
    }

    // Corner cuts name the authored cycle position. The letters u/U and v/V
    // record the lower and upper halves after a regular patch is reached.
    internal sealed class FormLimitCell
    {
        private readonly FormLimitCage? _ring;
        private readonly int _own;

        internal FormLimitCell(int face, string cuts, Point3d[] controls, double error, FormLimitCage? ring = null, int own = 0)
        {
            Face = face;
            Cuts = cuts;
            Controls = controls;
            Error = error;
            _ring = ring;
            _own = own;
        }

        internal int Face { get; }
        internal string Cuts { get; }
        internal Point3d[] Controls { get; }
        internal double Error { get; }
        internal bool IsPatch => _ring is null;

        internal Point3d Center()
        {
            if (_ring is { } ring)
                return ring.Middle(_own, ring.Step(Controls).Controls.ToArray());
            ReadOnlySpan<double> weights = [.125, .375, .375, .125];
            Vector3d sum = default;
            for (var i = 0; i < 16; i++)
                sum = sum.Add(Controls[i].OffsetFrom(default).Scale(weights[i / 4] * weights[i % 4]));
            return sum.AsPoint();
        }

        internal double Bend()
        {
            if (_ring is null)
            {
                var (u, v) = Bends();
                return u + v;
            }
            var corners = _ring._faces[_own];
            var origin = Controls[corners[0]];
            Vector3d area = default;
            for (var i = 1; i < corners.Length; i++)
                area = area.Add(Controls[corners[i - 1]].OffsetFrom(origin).Cross(Controls[corners[i]].OffsetFrom(origin)));
            if (!area.TryGetLengthAndDirection(out _, out var normal))
                return 0;
            var bend = 0d;
            foreach (var p in Controls)
                bend = Math.Max(bend, Math.Abs(p.OffsetFrom(origin).Dot(normal)));
            return bend;
        }

        private (double U, double V) Bends()
        {
            var a = Controls[0];
            var b = Controls[3];
            var c = Controls[12];
            var d = Controls[15];
            var regular = d.OffsetFrom(a).Cross(c.OffsetFrom(b)).TryGetLengthAndDirection(out _, out var normal);
            var twist = regular ? Math.Abs(a.OffsetFrom(default).Add(d.OffsetFrom(default))
                .Subtract(b.OffsetFrom(default)).Subtract(c.OffsetFrom(default)).Dot(normal)) * .125 : 0;
            return (Along(4, 1), Along(1, 4));

            double Along(int row, int stride)
            {
                var worst = 0d;
                for (var line = 0; line < 4; line++)
                {
                    var start = line * row;
                    for (var k = 1; k < 3; k++)
                    {
                        var t = k / 3d;
                        var chord = Controls[start].OffsetFrom(default).Scale(1 - t)
                            .Add(Controls[start + 3 * stride].OffsetFrom(default).Scale(t));
                        var delta = Controls[start + k * stride].OffsetFrom(chord.AsPoint());
                        worst = Math.Max(worst, regular ? Math.Abs(delta.Dot(normal)) : Math.Sqrt(delta.LengthSquared));
                    }
                }
                return worst + twist;
            }
        }

        private bool SplitU(double flat)
        {
            var (u, v) = Bends();
            var lengthU = Math.Max(Distance(3, 0), Distance(15, 12));
            var lengthV = Math.Max(Distance(12, 0), Distance(15, 3));
            return Math.Max(u, v) <= flat || lengthU > 8 * lengthV || lengthV > 8 * lengthU
                ? lengthU >= lengthV : u > v;

            double Distance(int i, int j) => Math.Sqrt(Controls[i].OffsetFrom(Controls[j]).LengthSquared);
        }

        internal FormLimitCell[] Split(double flat)
        {
            if (_ring is { } ring)
            {
                var refined = ring.Refine();
                var result = new FormLimitCell[4];
                for (var i = 0; i < 4; i++)
                    result[i] = refined.Create(4 * _own + i, Face, Cuts + (char)('0' + i));
                return result;
            }

            var acrossU = SplitU(flat);
            var step = acrossU ? 1 : 4;
            var low = new Point3d[16];
            var high = new Point3d[16];
            for (var line = 0; line < 4; line++)
            {
                var i = acrossU ? line * 4 : line;
                var a = Controls[i];
                var b = Controls[i + step];
                var c = Controls[i + 2 * step];
                var d = Controls[i + 3 * step];
                var ab = Half(a, b);
                var bc = Half(b, c);
                var cd = Half(c, d);
                var abc = Half(ab, bc);
                var bcd = Half(bc, cd);
                low[i] = a;
                low[i + step] = ab;
                low[i + 2 * step] = abc;
                low[i + 3 * step] = high[i] = Half(abc, bcd);
                high[i + step] = bcd;
                high[i + 2 * step] = cd;
                high[i + 3 * step] = d;
            }
            var error = Error + Gamma(3) * (Largest(Controls) + Error) + 3 * double.Epsilon;
            return [new(Face, Cuts + (acrossU ? 'u' : 'v'), low, error),
                new(Face, Cuts + (acrossU ? 'U' : 'V'), high, error)];

            static Point3d Half(Point3d a, Point3d b) =>
                a.OffsetFrom(default).Scale(.5).Add(b.OffsetFrom(default).Scale(.5)).AsPoint();
        }
    }

    // The walk may have tested a shifted shadow. Recover its stations on the *original*
    // surface using the same cut path. Each column triple sends three unit axes through
    // the actual subdivision masks, so finite sharpness and boundary rules stay identical.
    private sealed record WeightedRing(FormLimitCage Ring, int Face, SortedDictionary<int, double>[] Rows);
    private readonly Dictionary<(int, string), WeightedRing> _weights = [];

    internal SortedDictionary<int, double> Weights(FormLimitCell place, CancellationToken token = default)
    {
        var corners = 0;
        var (a, b, c, d) = (0d, 1d, 0d, 1d);
        foreach (var cut in place.Cuts)
            switch (cut)
            {
                case 'u': b = (a + b) * .5; break;
                case 'U': a = (a + b) * .5; break;
                case 'v': d = (c + d) * .5; break;
                case 'V': c = (c + d) * .5; break;
                default: corners++; break;
            }
        var root = place.Face;
        if (RegularNet(root) is { } first)
            return Mix(null, OnNet(first, .5 * (a + b), .5 * (c + d)));
        WeightedRing? parent = null;
        for (var depth = 0; depth <= corners; depth++)
        {
            token.ThrowIfCancellationRequested();
            var key = (root, place.Cuts[..depth]);
            if (!_weights.TryGetValue(key, out var ring))
            {
                if (parent is null)
                {
                    var (mesh, own, ids) = Ring(root);
                    var direct = Array.ConvertAll(ids, id => new SortedDictionary<int, double> { [id] = 1 });
                    ring = new(mesh, own, direct);
                }
                else
                {
                    var (step, rows) = RefinedRows(parent, token);
                    var child = 4 * parent.Face + place.Cuts[depth - 1] - '0';
                    var (mesh, own, ids) = step.Ring(child);
                    ring = new(mesh, own, Array.ConvertAll(ids, i => rows[i]));
                }
                _weights.Add(key, ring);
            }
            parent = ring;
        }
        var weighted = parent ?? throw new ArgumentException("Missing limit ring.", nameof(place));
        if (weighted.Ring.RegularNet(weighted.Face) is { } net)
            return Mix(weighted.Rows, OnNet(net, .5 * (a + b), .5 * (c + d)));
        var (refined, mapping) = RefinedRows(weighted, token);
        var values = Axes(refined.Points.Length, points => [weighted.Ring.Middle(weighted.Face, points)], token);
        return Mix(mapping, values[0]);
    }

    private static IEnumerable<(int Id, double Value)> OnNet(int[] net, double u, double v)
    {
        var x = Cubic(u);
        var y = Cubic(v);
        for (var i = 0; i < 16; i++)
            yield return (net[i], x[i % 4] * y[i / 4]);

        static double[] Cubic(double t)
        {
            var s = 1 - t;
            return [s * s * s / 6, (3 * t * t * t - 6 * t * t + 4) / 6,
                (3 * s * s * s - 6 * s * s + 4) / 6, t * t * t / 6];
        }
    }

    private static (FormLimitCage Mesh, SortedDictionary<int, double>[] Rows) RefinedRows(WeightedRing parent,
        CancellationToken token)
    {
        var mesh = parent.Ring.Refine();
        var weights = Axes(parent.Ring.Points.Length, points => parent.Ring.Step(points).Controls.ToArray(), token);
        return (mesh, Array.ConvertAll(weights, row => Mix(parent.Rows, row)));
    }

    private static List<(int, double)>[] Axes(int n, Func<Point3d[], Point3d[]> apply, CancellationToken token)
    {
        List<(int, double)>[]? output = null;
        var basis = new Point3d[n];
        for (var i = 0; i < n; i += 3)
        {
            token.ThrowIfCancellationRequested();
            Array.Clear(basis);
            basis[i] = new(1, 0, 0);
            if (i + 1 < n)
                basis[i + 1] = new(0, 1, 0);
            if (i + 2 < n)
                basis[i + 2] = new(0, 0, 1);
            var values = apply(basis);
            output ??= Array.ConvertAll(values, _ => new List<(int, double)>());
            for (var j = 0; j < values.Length; j++)
            {
                var point = values[j];
                if (point.X != 0)
                    output[j].Add((i, point.X));
                if (point.Y != 0 && i + 1 < n)
                    output[j].Add((i + 1, point.Y));
                if (point.Z != 0 && i + 2 < n)
                    output[j].Add((i + 2, point.Z));
            }
        }
        return output ?? [];
    }

    private static SortedDictionary<int, double> Mix(SortedDictionary<int, double>[]? rows,
        IEnumerable<(int Id, double Value)> entries)
    {
        var result = new SortedDictionary<int, double>();
        foreach (var (id, factor) in entries)
        {
            if (factor == 0)
                continue;
            if (rows is null)
                result[id] = result.GetValueOrDefault(id) + factor;
            else
                foreach (var (source, weight) in rows[id])
                    result[source] = result.GetValueOrDefault(source) + weight * factor;
        }
        return result;
    }

    internal Point3d OriginalCenter(FormLimitCell place, CancellationToken token = default)
    {
        Vector3d sum = default;
        foreach (var (id, weight) in Weights(place, token))
            sum = sum.Add(Points[id].OffsetFrom(default).Scale(weight));
        return sum.AsPoint();
    }
}
