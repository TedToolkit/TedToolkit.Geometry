// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's collected source corners in faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    private sealed class Joined
    {
        private readonly Dictionary<Cell, List<uint>> _grid = [];

        internal List<Point3d> Points { get; } = [];
        internal List<(uint A, uint B, uint C)> Triangles { get; set; } = [];
        internal List<uint> Parts { get; set; } = [];

        internal void Add(FacetShellData mesh, uint owner)
        {
            foreach (var (a, b, c) in mesh.Triangles)
            {
                if (a >= mesh.Points.Length || b >= mesh.Points.Length || c >= mesh.Points.Length)
                    continue;
                var (first, second, third) = (mesh.Points[a], mesh.Points[b], mesh.Points[c]);
                if (!first.IsFinite || !second.IsFinite || !third.IsFinite)
                    continue;
                var (i, j, k) = (Corner(first), Corner(second), Corner(third));
                if (i == j || j == k || k == i)
                    continue;
                Triangles.Add((i, j, k));
                Parts.Add(owner);
            }
        }

        internal FacetShellData Compact()
        {
            var remap = new uint[Points.Count];
            Array.Fill(remap, uint.MaxValue);
            var kept = new List<Point3d>();
            var triangles = new (uint, uint, uint)[Triangles.Count];
            for (var i = 0; i < triangles.Length; i++)
            {
                var (a, b, c) = Triangles[i];
                triangles[i] = (Use(a), Use(b), Use(c));
            }
            return new(kept.ToArray(), triangles);

            uint Use(uint original)
            {
                var id = remap[original];
                if (id != uint.MaxValue)
                    return id;
                id = (uint)kept.Count;
                remap[original] = id;
                kept.Add(Points[(int)original]);
                return id;
            }
        }

        private uint Corner(Point3d point)
        {
            const double width = 2 * Same;
            var cell = Cell.At(point, width);
            var (sx, sy, sz) = (Step(point.X / width), Step(point.Y / width), Step(point.Z / width));
            for (var dx = 0; dx <= 1; dx++)
            for (var dy = 0; dy <= 1; dy++)
            for (var dz = 0; dz <= 1; dz++)
            {
                if (!_grid.TryGetValue(cell.Shift(dx * sx, dy * sy, dz * sz), out var adjacent))
                    continue;
                foreach (var index in adjacent)
                {
                    if (Points[(int)index].OffsetFrom(point).LengthSquared <= Same * Same)
                        return index;
                }
            }
            var id = (uint)Points.Count;
            Points.Add(point);
            Save(_grid, cell, id);
            return id;

            static int Step(double value) => value - Math.Floor(value) < .5 ? -1 : 1;
        }
    }
}
