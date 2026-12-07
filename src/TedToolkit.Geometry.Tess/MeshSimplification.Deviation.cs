// Adapts the source-triangle search in SolidCore's solidcore-tess/src/simplify/nearest.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

public static partial class MeshSimplification
{
    private sealed class OriginalMesh
    {
        private readonly Triangle3d[] _facets;
        private readonly Bounds3d[] _boxes;
        private readonly int[] _order;
        private readonly Node _root;
        private readonly CancellationToken _cancellationToken;

        internal OriginalMesh(Point3d[] vertices, MeshTriangle[] triangles, CancellationToken cancellationToken)
        {
            _cancellationToken = cancellationToken;
            _facets = new Triangle3d[triangles.Length];
            _boxes = new Bounds3d[triangles.Length];
            _order = new int[triangles.Length];
            for (var i = 0; i < triangles.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = triangles[i];
                var facet = new Triangle3d(vertices[t.A], vertices[t.B], vertices[t.C]);
                _facets[i] = facet;
                _order[i] = i;
                _boxes[i] = new Bounds3d(facet.First).Include(facet.Second).Include(facet.Third);
            }
            _root = Build(0, _facets.Length);
        }

        internal double MeasureDeviation(ImmutableArray<Point3d> points, ImmutableArray<MeshTriangle> triangles,
            int[] seeds, double previous)
        {
            var worst = previous;
            for (var i = 0; i < points.Length; i++)
                Sample(points[i], seeds[i]);
            foreach (var t in triangles)
            {
                var a = points[t.A];
                var b = points[t.B];
                var c = points[t.C];
                const double third = 1d / 3;
                Sample(new((a.X + b.X + c.X) * third, (a.Y + b.Y + c.Y) * third, (a.Z + b.Z + c.Z) * third), seeds[t.A]);
            }
            return worst;

            void Sample(Point3d point, int seed)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                if (!point.IsFinite)
                    return;
                var best = DistanceToFacet(_facets[seed], point);
                if (!double.IsFinite(best))
                    best = double.PositiveInfinity;
                Search(_root, point, new Bounds3d(point), worst, ref best);
                if (double.IsFinite(best))
                    worst = Math.Max(worst, best);
            }
        }

        private static double DistanceToFacet(Triangle3d facet, Point3d point)
        {
            var (parameters, _, distance) = facet.ClosestPointTo(point);
            if (!(distance > 0) || parameters.X != 0 && parameters.Y != 0 && parameters.X != 1 - parameters.Y)
                return distance;

            // Line queries treat edges shorter than their modeling threshold as points.
            // The simplifier measures the full boundary of every retained source facet.
            distance = Math.Min(distance, ShortEdgeDistance(facet.First, facet.Second, point));
            distance = Math.Min(distance, ShortEdgeDistance(facet.First, facet.Third, point));
            return Math.Min(distance, ShortEdgeDistance(facet.Second, facet.Third, point));

            static double ShortEdgeDistance(Point3d start, Point3d end, Point3d target)
            {
                var direction = end.OffsetFrom(start);
                if (!(direction.LengthSquared < Line3d.SquaredZero))
                    return double.PositiveInfinity;

                var scale = direction.MaximumMagnitude;
                if (scale == 0)
                    return double.PositiveInfinity;

                // Scale before projection so squaring a very short edge cannot erase its direction.
                var scaled = direction.Divide(scale);
                var offset = target.OffsetFrom(start);
                var along = offset.Dot(scaled);
                if (!(along > 0))
                    return offset.Length;

                var endAlong = scale * scaled.LengthSquared;
                if (along >= endAlong)
                    return target.OffsetFrom(end).Length;

                return offset.Subtract(direction.Scale(along / endAlong)).Length;
            }
        }

        private void Search(Node node, Point3d point, Bounds3d target, double worst, ref double best)
        {
            if (best <= worst || node.Bounds.MinimumDistanceTo(target) >= best)
                return;
            if (node.Left is { } left)
            {
                Search(left, point, target, worst, ref best);
                Search(node.Right!, point, target, worst, ref best);
                return;
            }
            for (var i = node.Start; i < node.Start + node.Count && best > worst; i++)
            {
                var index = _order[i];
                if (_boxes[index].MinimumDistanceTo(target) >= best)
                    continue;
                var distance = DistanceToFacet(_facets[index], point);
                if (distance < best)
                    best = distance;
            }
        }

        private Node Build(int start, int count)
        {
            _cancellationToken.ThrowIfCancellationRequested();
            var bounds = Bounds3d.Empty;
            var centers = Bounds3d.Empty;
            var end = start + count;
            for (var i = start; i < end; i++)
            {
                var box = _boxes[_order[i]];
                bounds = bounds.Union(box);
                centers = centers.Include(box.Midpoint);
            }
            if (count <= 8)
                return new(bounds, start, count, null, null);

            var size = centers.Size;
            var axis = size.X >= size.Y && size.X >= size.Z ? 0 : size.Y >= size.Z ? 1 : 2;
            var pivot = Read(centers.Midpoint, axis);
            var split = start;
            for (var i = start; i < end; i++)
                if (Read(_boxes[_order[i]].Midpoint, axis) < pivot)
                {
                    (_order[i], _order[split]) = (_order[split], _order[i]);
                    split++;
                }
            // Keep recursion balanced even when most triangle centers coincide.
            if (split <= start + count / 8 || split >= end - count / 8)
                split = start + count / 2;
            return new(bounds, start, count, Build(start, split - start), Build(split, end - split));

            static double Read(Point3d p, int axis) => axis == 0 ? p.X : axis == 1 ? p.Y : p.Z;
        }

        private sealed record Node(Bounds3d Bounds, int Start, int Count, Node? Left, Node? Right);
    }
}
