// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the source-face ear clipping in SolidCore's faceted_exchange/triangulate.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetPolygonTriangulation
{
    private static (uint A, uint B, uint C)[] Clip(List<Point2d> points, List<int> ring)
    {
        var low = new Point2d(double.MaxValue, double.MaxValue);
        var high = new Point2d(double.MinValue, double.MinValue);
        foreach (var point in points)
        {
            low = new(double.MinNumber(low.X, point.X), double.MinNumber(low.Y, point.Y));
            high = new(double.MaxNumber(high.X, point.X), double.MaxNumber(high.Y, point.Y));
        }
        var local = points.Select(p => new Point2d(p.X - low.X, p.Y - low.Y)).ToArray();
        var size = Math.Max(0, double.MaxNumber(high.X - low.X, high.Y - low.Y));
        var off = Math.Max(1e-9 * size, 1e-4);
        var noise = Math.Max(1e-12 * size * size, 1e-14);
        var triangles = new List<(uint A, uint B, uint C)>();
        while (ring.Count > 3)
        {
            var cut = Find(i => CanClip(i, 0));
            if (cut >= 0)
                AddTriangle(cut);
            else
            {
                cut = Find(i => Math.Abs(Lean(Corner(i))) <= off);
                if (cut < 0)
                {
                    // Preserve the shared edges even when a damaged ring has no empty ear.
                    cut = Find(i => CanClip(i, noise));
                    if (cut < 0)
                        cut = Find(i => Lean(Corner(i)) > off);
                    cut = Math.Max(cut, 0);
                    AddTriangle(cut);
                }
            }
            ring.RemoveAt(cut);
        }

        if (ring.Count == 3)
        {
            var (a, b, c) = (local[ring[0]], local[ring[1]], local[ring[2]]);
            var longest = double.MaxNumber(Hypot(a, b), double.MaxNumber(Hypot(b, c), Hypot(c, a)));
            if (longest > 0 && Math.Abs(Turn(a, b, c)) / longest > off)
                triangles.Add(((uint)ring[0], (uint)ring[1], (uint)ring[2]));
        }
        return triangles.ToArray();

        int Find(Func<int, bool> accept)
        {
            for (var i = 0; i < ring.Count; i++)
            {
                if (accept(i))
                    return i;
            }
            return -1;
        }

        (Point2d A, Point2d B, Point2d C) Corner(int i) =>
            (local[ring[Before(i, ring.Count)]], local[ring[i]], local[ring[After(i, ring.Count)]]);

        bool CanClip(int i, double within)
        {
            var corner = Corner(i);
            if (!(Lean(corner) > off))
                return false;
            var (a, b, c) = corner;
            foreach (var id in ring)
            {
                var p = local[id];
                if (!Same(p, a) && !Same(p, b) && !Same(p, c) &&
                    Turn(a, b, p) >= within && Turn(b, c, p) >= within && Turn(c, a, p) >= within)
                    return false;
            }
            return true;
        }

        void AddTriangle(int cut) => triangles.Add(((uint)ring[Before(cut, ring.Count)], (uint)ring[cut],
            (uint)ring[After(cut, ring.Count)]));
    }

    private static double Lean((Point2d A, Point2d B, Point2d C) corner)
    {
        var length = Math.Sqrt(FarSquared(corner.A, corner.C));
        return length > 0 ? Turn(corner.A, corner.B, corner.C) / length : 0;
    }

    private static double Hypot(Point2d a, Point2d b) => double.Hypot(b.X - a.X, b.Y - a.Y);
}
