// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's bounded source normalization in mesh_reconstruction/mod.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal enum FacetReconstructionRefusal
{
    None,
    Tolerance,
    TriangleLimit,
    PositionLimit,
    CoordinateRange,
    WeldWorkLimit,
    MissingVertex,
    EmptySurface,
    DegenerateTriangle,
    NonManifold,
}

internal readonly record struct FacetReconstructionAxis(Vector3d Direction, double DoubledArea);

internal static partial class FacetReconstructionInput
{
    private const int MaximumTriangles = 50_000;
    private const int MaximumPositions = MaximumTriangles * 3;
    private const int MaximumWeldComparisons = 8_000_000;

    internal static FacetReconstructionRefusal Prepare(FacetShellData mesh, double tolerance, out FacetShellData prepared,
        out FacetReconstructionAxis[] axes)
    {
        prepared = default;
        axes = [];
        if (!(tolerance >= 1e-6 && tolerance <= 1))
            return FacetReconstructionRefusal.Tolerance;
        if (mesh.Triangles.Length > MaximumTriangles)
            return FacetReconstructionRefusal.TriangleLimit;
        if (mesh.Points.Length > MaximumPositions)
            return FacetReconstructionRefusal.PositionLimit;

        var size = Size(mesh.Points);
        var epsilon = WeldingTolerance(size, tolerance);
        var refusal = WeldPoints(mesh.Points, epsilon, out var welded, out var remap);
        if (refusal != FacetReconstructionRefusal.None)
            return refusal;
        refusal = FilterTriangles(mesh.Triangles, remap, welded, out var kept);
        if (refusal != FacetReconstructionRefusal.None)
            return refusal;
        var compact = Compact(welded, kept);
        if (!FacetSourceMesh.TryOrient(compact.Points, compact.Triangles, out var oriented, normalizeClosedComponents: false))
            return FacetReconstructionRefusal.MissingVertex;
        var result = new FacetShellData(compact.Points, oriented);
        var closed = IsClosed(oriented);
        if (closed && FacetSourceMesh.Measure(compact.Points, oriented, 1_000).SignedVolume < 0)
        {
            for (var i = 0; i < oriented.Length; i++)
            {
                var (a, b, c) = oriented[i];
                oriented[i] = (a, c, b);
            }
        }
        refusal = ClassifyAxes(result, out var candidates);
        if (refusal != FacetReconstructionRefusal.None)
            return refusal;
        if (!closed)
            return FacetReconstructionRefusal.NonManifold;
        prepared = result;
        axes = candidates;
        return FacetReconstructionRefusal.None;
    }

    private static FacetReconstructionRefusal WeldPoints(Point3d[] input, double epsilon, out List<Point3d> positions, out uint[] remap)
    {
        positions = [];
        remap = new uint[input.Length];
        if (!double.IsFinite(epsilon))
            return FacetReconstructionRefusal.CoordinateRange;
        foreach (var point in input)
        {
            if (!point.IsFinite || point.OffsetFrom(default).MaximumMagnitude / epsilon > 1e15)
                return FacetReconstructionRefusal.CoordinateRange;
        }
        var grid = new Dictionary<(long X, long Y, long Z), List<uint>>();
        var comparisons = 0;
        for (var i = 0; i < input.Length; i++)
        {
            var point = input[i];
            var cell = ((long)Math.Floor(point.X / epsilon), (long)Math.Floor(point.Y / epsilon), (long)Math.Floor(point.Z / epsilon));
            var (x, y, z) = cell;
            uint? found = null;
            // A match ends only the current cell search. The final matching cell determines the source representative.
            for (var dx = -1; dx <= 1; dx++)
            for (var dy = -1; dy <= 1; dy++)
            for (var dz = -1; dz <= 1; dz++)
            {
                if (!grid.TryGetValue((x + dx, y + dy, z + dz), out var neighbors))
                    continue;
                foreach (var id in neighbors)
                {
                    if (++comparisons > MaximumWeldComparisons)
                        return FacetReconstructionRefusal.WeldWorkLimit;
                    if (Math.Sqrt(point.OffsetFrom(positions[(int)id]).LengthSquared) <= epsilon)
                    {
                        found = id;
                        break;
                    }
                }
            }
            if (found is { } kept)
                remap[i] = kept;
            else
            {
                var id = (uint)positions.Count;
                positions.Add(point);
                remap[i] = id;
                if (!grid.TryGetValue(cell, out var neighbors))
                {
                    neighbors = [];
                    grid.Add(cell, neighbors);
                }
                neighbors.Add(id);
            }
        }
        return FacetReconstructionRefusal.None;
    }

    internal static FacetReconstructionRefusal ClassifyAxes(FacetShellData mesh, out FacetReconstructionAxis[] axes,
        bool requireAllNormals = true)
    {
        axes = [];
        var directions = new SortedDictionary<(long, long, long), FacetReconstructionAxis>();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            var origin = mesh.Points[a];
            var normal = mesh.Points[b].OffsetFrom(origin).Cross(mesh.Points[c].OffsetFrom(origin));
            var area = Math.Sqrt(normal.LengthSquared);
            if (!(area > 1e-9 && double.IsFinite(area)))
            {
                if (requireAllNormals)
                    return FacetReconstructionRefusal.DegenerateTriangle;
                continue;
            }
            var n = normal.Divide(area);
            if (n.X < -1e-8 || Math.Abs(n.X) <= 1e-8 && (n.Y < -1e-8 || Math.Abs(n.Y) <= 1e-8 && n.Z < 0))
                n = n.Scale(-1);
            var key = (Bin(n.X), Bin(n.Y), Bin(n.Z));
            if (directions.TryGetValue(key, out var prior))
                directions[key] = prior with { DoubledArea = prior.DoubledArea + area };
            else
                directions.Add(key, new(n, area));
        }
        axes = directions.Values.OrderByDescending(axis => axis.DoubledArea).ToArray();
        return FacetReconstructionRefusal.None;

        static long Bin(double coordinate) => (long)Math.Round(coordinate * 1e7, MidpointRounding.AwayFromZero);
    }

    internal static bool IsClosed((uint A, uint B, uint C)[] triangles)
    {
        var edges = new Dictionary<(uint, uint), (int Count, int Balance)>();
        foreach (var (a, b, c) in triangles)
        {
            Add(a, b);
            Add(b, c);
            Add(c, a);
        }
        return edges.Values.All(edge => edge == (2, 0));

        void Add(uint a, uint b)
        {
            var key = EdgeKey(a, b);
            var (count, balance) = edges.GetValueOrDefault(key);
            edges[key] = (count + 1, balance + (a < b ? 1 : -1));
        }
    }

    internal static double WeldingTolerance(double size, double tolerance) =>
        Math.Max(1e-9, Math.Min(Math.Max(size, 1) * 1e-7, tolerance * .01));

    internal static double Size(Point3d[] positions)
    {
        if (positions.Length == 0)
            return 0;
        var min = positions[0];
        var max = min;
        foreach (var point in positions)
        {
            min = new(double.MinNumber(min.X, point.X), double.MinNumber(min.Y, point.Y), double.MinNumber(min.Z, point.Z));
            max = new(double.MaxNumber(max.X, point.X), double.MaxNumber(max.Y, point.Y), double.MaxNumber(max.Z, point.Z));
        }
        return Math.Sqrt(max.OffsetFrom(min).LengthSquared);
    }

    private static (uint Low, uint High) EdgeKey(uint a, uint b) => a <= b ? (a, b) : (b, a);
}
