using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

public static partial class MeshSimplification
{
    private sealed class MeshCollapser
    {
        private const double BoundaryWeight = 10;
        private const double MinimumTurnCosine = .2;
        private readonly Point3d[] _positions;
        private readonly MeshTriangle[] _triangles;
        private readonly Quadric[] _quadrics;
        private readonly int[] _versions;
        private readonly bool[] _retired;
        private readonly bool[] _removed;
        private readonly List<int>[] _incident;
        private readonly int[] _seeds;
        private readonly int[] _merged;
        private readonly CancellationToken _cancellationToken;
        private readonly PriorityQueue<CollapseCandidate, (double Cost, int First, int Second)> _queue = new();
        private readonly List<int> _shared = [];
        private readonly HashSet<int> _firstNeighbors = [];
        private readonly HashSet<int> _secondNeighbors = [];

        internal MeshCollapser(Point3d[] positions, MeshTriangle[] triangles, CancellationToken cancellationToken)
        {
            _cancellationToken = cancellationToken;
            _positions = (Point3d[])positions.Clone();
            _triangles = (MeshTriangle[])triangles.Clone();
            _quadrics = new Quadric[positions.Length];
            _versions = new int[positions.Length];
            _retired = new bool[positions.Length];
            _removed = new bool[triangles.Length];
            _incident = new List<int>[positions.Length];
            _seeds = new int[positions.Length];
            _merged = new int[positions.Length];
            TriangleCount = triangles.Length;
            for (var i = 0; i < _incident.Length; i++)
            {
                _incident[i] = [];
                _merged[i] = i;
            }

            var sides = new (int First, int Second, int Triangle)[3 * triangles.Length];
            for (var i = 0; i < triangles.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = triangles[i];
                var origin = positions[t.A];
                if (TryUnit(Normal(origin, positions[t.B], positions[t.C]), out var n))
                {
                    var q = Quadric.FromPlane(n, origin, 1);
                    _quadrics[t.A] = _quadrics[t.A].Add(q);
                    _quadrics[t.B] = _quadrics[t.B].Add(q);
                    _quadrics[t.C] = _quadrics[t.C].Add(q);
                }
                _incident[t.A].Add(i);
                _incident[t.B].Add(i);
                _incident[t.C].Add(i);
                sides[3 * i] = Side(t.A, t.B, i);
                sides[3 * i + 1] = Side(t.B, t.C, i);
                sides[3 * i + 2] = Side(t.C, t.A, i);
            }
            for (var i = 0; i < _incident.Length; i++)
                _seeds[i] = _incident[i][0];

            Array.Sort(sides);
            var at = 0;
            while (at < sides.Length)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (a, b, triangle) = sides[at];
                var next = at + 1;
                while (next < sides.Length && sides[next].First == a && sides[next].Second == b)
                    next++;
                if (next == at + 1)
                {
                    var t = triangles[triangle];
                    var n = Normal(positions[t.A], positions[t.B], positions[t.C]);
                    if (TryUnit(positions[b].OffsetFrom(positions[a]).Cross(n), out var across))
                    {
                        var q = Quadric.FromPlane(across, positions[a], BoundaryWeight);
                        _quadrics[a] = _quadrics[a].Add(q);
                        _quadrics[b] = _quadrics[b].Add(q);
                    }
                }
                at = next;
            }
            for (var i = 0; i < sides.Length; i++)
            {
                var (a, b, _) = sides[i];
                if (i == 0 || sides[i - 1].First != a || sides[i - 1].Second != b)
                    Offer(a, b);
            }

            static (int, int, int) Side(int a, int b, int t) => (Math.Min(a, b), Math.Max(a, b), t);
        }

        internal int TriangleCount { get; private set; }

        internal void CollapseTo(int target)
        {
            while (TriangleCount > target && _queue.TryDequeue(out var candidate, out _))
            {
                _cancellationToken.ThrowIfCancellationRequested();
                var (first, second, versionFirst, versionSecond, point) = candidate;
                if (_retired[first] || _retired[second] || _versions[first] != versionFirst || _versions[second] != versionSecond)
                    continue;
                if (TryCollapse(first, second, point))
                {
                    ReadNeighbors(first, _firstNeighbors);
                    foreach (var neighbor in _firstNeighbors)
                        Offer(Math.Min(first, neighbor), Math.Max(first, neighbor));
                }
            }
        }

        private void Offer(int first, int second)
        {
            var q = _quadrics[first].Add(_quadrics[second]);
            var a = _positions[first];
            var b = _positions[second];
            var middle = new Point3d((a.X + b.X) * .5, (a.Y + b.Y) * .5, (a.Z + b.Z) * .5);
            var best = default(Point3d);
            var cost = double.PositiveInfinity;
            if (q.TryMinimize(out var minimum) && minimum.OffsetFrom(middle).LengthSquared <= 4 * a.OffsetFrom(b).LengthSquared)
                Consider(minimum);
            Consider(a);
            Consider(b);
            if (middle.IsFinite)
                Consider(middle);
            if (double.IsFinite(cost))
                _queue.Enqueue(new(first, second, _versions[first], _versions[second], best), (cost, first, second));

            void Consider(Point3d point)
            {
                var value = q.Evaluate(point);
                if (value < cost)
                    (best, cost) = (point, value);
            }
        }

        private bool TryCollapse(int first, int second, Point3d point)
        {
            var a = _incident[first];
            var b = _incident[second];
            _shared.Clear();
            foreach (var face in b)
                if (!_removed[face] && HasCorner(_triangles[face], first))
                    _shared.Add(face);
            if (_shared.Count == 0)
                return false;
            ReadNeighbors(first, _firstNeighbors);
            ReadNeighbors(second, _secondNeighbors);
            // A new link between two other neighbors would join distinct sheets.
            if (_firstNeighbors.Count(_secondNeighbors.Contains) > _shared.Count)
                return false;
            if (!RespectsWinding(a, second) || !RespectsWinding(b, first))
                return false;

            foreach (var shared in _shared)
                _removed[shared] = true;
            TriangleCount -= _shared.Count;
            a.RemoveAll(face => _removed[face]);
            foreach (var face in b)
            {
                if (_removed[face])
                    continue;
                var t = _triangles[face];
                _triangles[face] = new(t.A == second ? first : t.A, t.B == second ? first : t.B,
                    t.C == second ? first : t.C, t.Face);
                a.Add(face);
            }
            b.Clear();
            _quadrics[first] = _quadrics[first].Add(_quadrics[second]);
            _positions[first] = point;
            _retired[second] = true;
            _merged[second] = first;
            _versions[first]++;
            _versions[second]++;
            return true;

            bool RespectsWinding(List<int> incident, int other)
            {
                foreach (var face in incident)
                {
                    var t = _triangles[face];
                    if (_removed[face] || HasCorner(t, other))
                        continue;
                    var before = Normal(_positions[t.A], _positions[t.B], _positions[t.C]);
                    var after = Normal(Move(t.A), Move(t.B), Move(t.C));
                    var oldLength = Math.Sqrt(before.LengthSquared);
                    var length = Math.Sqrt(after.LengthSquared);
                    if (!(length > 0 && double.IsFinite(length)) ||
                        oldLength > 0 && before.Dot(after) < MinimumTurnCosine * oldLength * length)
                        return false;
                }
                return true;
            }

            Point3d Move(int corner) => corner == first || corner == second ? point : _positions[corner];
        }

        private void ReadNeighbors(int vertex, HashSet<int> neighbors)
        {
            neighbors.Clear();
            foreach (var face in _incident[vertex])
                if (!_removed[face])
                {
                    var t = _triangles[face];
                    neighbors.Add(t.A);
                    neighbors.Add(t.B);
                    neighbors.Add(t.C);
                }
            neighbors.Remove(vertex);
        }

        internal (ImmutableArray<Point3d> Vertices, ImmutableArray<MeshTriangle> Triangles, int[] Seeds, LevelFans Fans) Snapshot()
        {
            var map = new int[_positions.Length];
            Array.Fill(map, -1);
            var vertices = ImmutableArray.CreateBuilder<Point3d>();
            var facets = ImmutableArray.CreateBuilder<MeshTriangle>(TriangleCount);
            var seeds = new List<int>();
            for (var i = 0; i < _triangles.Length; i++)
                if (!_removed[i])
                {
                    _cancellationToken.ThrowIfCancellationRequested();
                    var t = _triangles[i];
                    facets.Add(new(Use(t.A), Use(t.B), Use(t.C), t.Face));
                }
            var faces = facets.MoveToImmutable();
            // Each retained vertex's incident triangle fan, in snapshot triangle order, seeds the reverse search.
            var start = new int[vertices.Count + 1];
            foreach (var t in faces)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                start[t.A + 1]++;
                start[t.B + 1]++;
                start[t.C + 1]++;
            }
            for (var i = 1; i < start.Length; i++)
                start[i] += start[i - 1];
            var fill = (int[])start.Clone();
            var around = new int[start[^1]];
            for (var i = 0; i < faces.Length; i++)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                var t = faces[i];
                around[fill[t.A]++] = i;
                around[fill[t.B]++] = i;
                around[fill[t.C]++] = i;
            }
            // Follow the first corner of each source triangle to its surviving vertex, when that vertex remains in a facet.
            var parent = (int[])_merged.Clone();
            var vertex = new int[_triangles.Length];
            for (var i = 0; i < _triangles.Length; i++)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                var survivor = _triangles[i].A;
                while (parent[survivor] != survivor)
                {
                    parent[survivor] = parent[parent[survivor]];
                    survivor = parent[survivor];
                }
                vertex[i] = map[survivor];
            }
            return (vertices.ToImmutable(), faces, seeds.ToArray(), new(vertex, start, around));

            int Use(int index)
            {
                if (map[index] >= 0)
                    return map[index];
                map[index] = vertices.Count;
                vertices.Add(_positions[index]);
                seeds.Add(_seeds[index]);
                return map[index];
            }
        }

        private readonly record struct CollapseCandidate(int First, int Second, int FirstVersion, int SecondVersion, Point3d Point);
    }

    private readonly record struct Quadric(double XX, double XY, double XZ, double XW, double YY,
        double YZ, double YW, double ZZ, double ZW, double WW)
    {
        internal static Quadric FromPlane(Vector3d n, Point3d origin, double weight)
        {
            var (x, y, z) = (n.X, n.Y, n.Z);
            var w = -(x * origin.X + y * origin.Y + z * origin.Z);
            return new(x * x * weight, x * y * weight, x * z * weight, x * w * weight, y * y * weight,
                y * z * weight, y * w * weight, z * z * weight, z * w * weight, w * w * weight);
        }

        internal Quadric Add(Quadric other) => new(XX + other.XX, XY + other.XY, XZ + other.XZ, XW + other.XW,
            YY + other.YY, YZ + other.YZ, YW + other.YW, ZZ + other.ZZ, ZW + other.ZW, WW + other.WW);

        internal double Evaluate(Point3d p)
        {
            var (x, y, z) = (p.X, p.Y, p.Z);
            return Math.Max(0, XX * x * x + 2 * XY * x * y + 2 * XZ * x * z + 2 * XW * x + YY * y * y +
                2 * YZ * y * z + 2 * YW * y + ZZ * z * z + 2 * ZW * z + WW);
        }

        internal bool TryMinimize(out Point3d point)
        {
            var yyzz = YY * ZZ - YZ * YZ;
            var xyzz = XY * ZZ - YZ * XZ;
            var xyyz = XY * YZ - YY * XZ;
            var determinant = XX * yyzz - XY * xyzz + XZ * xyyz;
            var scale = Math.Abs(XX) + Math.Abs(YY) + Math.Abs(ZZ);
            if (!(Math.Abs(determinant) > 1e-12 * (scale * scale * scale)))
            {
                point = default;
                return false;
            }
            var (a, b, c) = (-XW, -YW, -ZW);
            point = new((a * yyzz - XY * (b * ZZ - YZ * c) + XZ * (b * YZ - YY * c)) / determinant,
                (XX * (b * ZZ - YZ * c) - a * xyzz + XZ * (XY * c - b * XZ)) / determinant,
                (XX * (YY * c - b * YZ) - XY * (XY * c - b * XZ) + a * xyyz) / determinant);
            return point.IsFinite;
        }
    }
}
