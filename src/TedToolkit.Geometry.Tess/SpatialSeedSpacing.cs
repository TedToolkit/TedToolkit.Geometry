// Adapts the spatial grid in SolidCore's solidcore-tess/src/mesher/mod.rs::mesh_seeds. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal sealed class SpatialSeedSpacing(double step, Point3d origin)
{
    private const double Gap = .8;
    private const double CellCoordinateLimit = 1L << 45;
    private readonly Dictionary<(long X, long Y, long Z), List<Point3d>> _cells = [];
    private readonly List<Point3d> _unbucketed = [];

    internal void AddBoundary(Point3d point)
    {
        if (Cell(point) is { } key)
            Add(key, point);
        else
            _unbucketed.Add(point);
    }

    internal bool TryAddSeed(Point3d point, double localStep)
    {
        if (IsNear(point, _unbucketed, localStep))
            return false;
        if (Cell(point) is not { } key)
        {
            foreach (var other in _cells.Values)
                if (IsNear(point, other, localStep))
                    return false;
            _unbucketed.Add(point);
            return true;
        }

        for (var x = key.X - 1; x <= key.X + 1; x++)
            for (var y = key.Y - 1; y <= key.Y + 1; y++)
                for (var z = key.Z - 1; z <= key.Z + 1; z++)
                    if (_cells.TryGetValue((x, y, z), out var bucket) && IsNear(point, bucket, localStep))
                        return false;
        Add(key, point);
        return true;
    }

    private (long X, long Y, long Z)? Cell(Point3d point)
    {
        var offset = point.OffsetFrom(origin).Divide(step);
        // At very large offsets, rounding can span a cell boundary. Search directly there.
        return offset.MaximumMagnitude < CellCoordinateLimit
            ? ((long)Math.Floor(offset.X), (long)Math.Floor(offset.Y), (long)Math.Floor(offset.Z))
            : null;
    }

    private static bool IsNear(Point3d point, List<Point3d> points, double localStep)
    {
        foreach (var other in points)
            if (point.OffsetFrom(other).Divide(localStep).Length < Gap)
                return true;
        return false;
    }

    private void Add((long X, long Y, long Z) key, Point3d point)
    {
        if (!_cells.TryGetValue(key, out var bucket))
            _cells.Add(key, bucket = []);
        bucket.Add(point);
    }
}
