// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the three-dimensional DDA in geom/grid.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>An element whose bounds intersect a grid ray.</summary>
/// <param name="ElementIndex">The element's original index in the grid.</param>
/// <param name="Value">The payload registered with those bounds.</param>
/// <param name="Distances">The entry and exit distances along the unit ray direction in model units.
/// Entry can be negative when the origin is inside the element.</param>
/// <typeparam name="T">The type of the indexed data.</typeparam>
public readonly record struct VoxelRayHit<T>(int ElementIndex, T Value, ParameterInterval Distances);

public sealed partial class VoxelGrid3d<T>
{
    /// <summary>Starts an independent walk of a forward ray through the grid.</summary>
    /// <param name="origin">The finite ray origin.</param>
    /// <param name="direction">A finite direction of length at least 1e-6, normalized by the query.</param>
    /// <returns>The walk, or null when the forward ray misses the grid.</returns>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArithmeticException">The crossing distances are outside the finite numeric range.</exception>
    public RayTraversal? BeginRayTraversal(Point3d origin, Vector3d direction)
    {
        if (!origin.IsFinite)
            throw new ArgumentException("A finite ray origin is required.", nameof(origin));
        if (!direction.TryGetLengthAndDirection(out var length, out var unit) || length < 1e-6)
            throw new ArgumentException("A finite ray direction of length at least 1e-6 is required.", nameof(direction));

        if (Bounds.Contains(origin))
        {
            var voxel = Locate(origin);
            if (TryGetLineInterval(BoundsAt(voxel), origin, unit, out var local))
                return new(this, origin, unit, voxel, local.Min);
        }
        if (!TryGetLineInterval(Bounds, origin, unit, out var crossing) || crossing.Max < 0)
            return null;

        var distance = Math.Max(0, crossing.Min);
        var point = new Point3d(Math.FusedMultiplyAdd(unit.X, distance, origin.X),
            Math.FusedMultiplyAdd(unit.Y, distance, origin.Y), Math.FusedMultiplyAdd(unit.Z, distance, origin.Z));
        var first = new VoxelIndex(_x.EnteringIndex(point.X, unit.X), _y.EnteringIndex(point.Y, unit.Y),
            _z.EnteringIndex(point.Z, unit.Z));
        var contact = Locate(point);
        return new(this, origin, unit, first, distance, contact != first ? contact : null);
    }

    private static bool TryGetLineInterval(Bounds3d bounds, Point3d origin, Vector3d direction, out ParameterInterval interval)
    {
        interval = default;
        var min = bounds.Min;
        var max = bounds.Max;
        var enter = double.NegativeInfinity;
        var exit = double.PositiveInfinity;
        if (!Clip(min.X, max.X, origin.X, direction.X, ref enter, ref exit) ||
            !Clip(min.Y, max.Y, origin.Y, direction.Y, ref enter, ref exit) ||
            !Clip(min.Z, max.Z, origin.Z, direction.Z, ref enter, ref exit))
            return false;
        if (!double.IsFinite(enter) || !double.IsFinite(exit))
            throw new ArithmeticException("The line crossing distance exceeds double precision.");
        interval = new(enter, exit);
        return true;

        static bool Clip(double min, double max, double origin, double direction, ref double enter, ref double exit)
        {
            if (direction == 0)
                return min <= origin && origin <= max;
            var a = (min - origin) / direction;
            var b = (max - origin) / direction;
            enter = Math.Max(enter, Math.Min(a, b));
            exit = Math.Min(exit, Math.Max(a, b));
            return enter <= exit;
        }
    }

    /// <summary>A single ray walk with independent position and element visitation state.</summary>
    public sealed class RayTraversal
    {
        private readonly VoxelGrid3d<T> _grid;
        private readonly Point3d _origin;
        private readonly Vector3d _direction;
        private readonly HashSet<int> _reported = [];
        private readonly int _stepX;
        private readonly int _stepY;
        private readonly int _stepZ;
        private VoxelIndex _voxel;
        private double _nextX;
        private double _nextY;
        private double _nextZ;
        private VoxelIndex? _entryContact;

        internal RayTraversal(VoxelGrid3d<T> grid, Point3d origin, Vector3d direction, VoxelIndex first, double entry,
            VoxelIndex? entryContact = null)
        {
            _grid = grid;
            _origin = origin;
            _direction = direction;
            _voxel = first;
            _entryContact = entryContact;
            EntryDistance = entry;
            _stepX = Math.Sign(direction.X);
            _stepY = Math.Sign(direction.Y);
            _stepZ = Math.Sign(direction.Z);
            _nextX = NextPlane(grid._x, first.X, origin.X, direction.X, _stepX);
            _nextY = NextPlane(grid._y, first.Y, origin.Y, direction.Y, _stepY);
            _nextZ = NextPlane(grid._z, first.Z, origin.Z, direction.Z, _stepZ);
        }

        /// <summary>Gets the cell to visit next, or null after the walk exits the grid.</summary>
        public VoxelIndex? CurrentVoxel => HasExited ? null : _voxel;

        /// <summary>Gets the entry distance of the current cell, or the last crossing distance on exit.</summary>
        public double EntryDistance { get; private set; }

        /// <summary>Gets whether the walk has left the grid.</summary>
        public bool HasExited { get; private set; }

        internal Line3d Line => new(_origin, _direction);

        /// <summary>Walks to the next cell with eligible, previously unreported elements.</summary>
        /// <param name="hits">The returned crossings, sorted by entry distance with input order breaking ties.</param>
        /// <param name="maximumDistance">The inclusive upper bound on the entry distance, or positive infinity.</param>
        /// <returns>True when at least one element is returned. The final batch can accompany a grid exit.</returns>
        /// <remarks>Distances use the normalized direction. Elements can cross more than one cell and are
        /// reported once per walk. A box registered outside the grid can be reported from a clamped boundary cell.
        /// The limit filters candidates as their cells are visited.</remarks>
        /// <exception cref="ArgumentOutOfRangeException">The distance limit is negative or NaN.</exception>
        /// <exception cref="ArithmeticException">An element's crossing distances exceed double precision.</exception>
        public bool TryMoveNext(out VoxelRayHit<T>[] hits, double maximumDistance = double.PositiveInfinity)
        {
            if (!(maximumDistance >= 0))
                throw new ArgumentOutOfRangeException(nameof(maximumDistance));

            hits = [];
            if (HasExited)
                return false;

            var batch = new List<VoxelRayHit<T>>();
            if (_entryContact is { } contact)
                Collect(contact, batch, maximumDistance, EntryDistance);
            _entryContact = null;
            do
            {
                Collect(_voxel, batch, maximumDistance);
                Advance(batch, maximumDistance);
            } while (!HasExited && batch.Count == 0);

            if (batch.Count == 0)
                return false;
            batch.Sort(static (a, b) =>
            {
                var distance = a.Distances.Min.CompareTo(b.Distances.Min);
                return distance == 0 ? a.ElementIndex.CompareTo(b.ElementIndex) : distance;
            });
            hits = batch.ToArray();
            return true;
        }

        private void Collect(VoxelIndex voxel, List<VoxelRayHit<T>> batch, double maximumDistance, double? crossing = null)
        {
            foreach (var index in CollectionsMarshal.AsSpan(_grid._voxels[_grid.Flatten(voxel)]))
            {
                if (_reported.Contains(index))
                    continue;
                var element = _grid._elements[index];
                if (!TryGetLineInterval(element.Bounds, _origin, _direction, out var interval) ||
                    interval.Max < -IndexTolerance || interval.Min > maximumDistance ||
                    crossing is { } at && (at < interval.Min || at > interval.Max))
                    continue;
                _reported.Add(index);
                batch.Add(new(index, element.Value, interval));
            }
        }

        private void Advance(List<VoxelRayHit<T>> batch, double maximumDistance)
        {
            // Match the native Z, Y, X tie order and always advance an address.
            var next = Math.Min(_nextX, Math.Min(_nextY, _nextZ));
            if (!double.IsFinite(next))
                throw new ArithmeticException("The next grid plane distance exceeds double precision.");
            EntryDistance = Math.Max(EntryDistance, next);
            var x = _nextX == next;
            var y = _nextY == next;
            var z = _nextZ == next;

            // At an edge or corner, the cell that owns the exact contact may not be among
            // the cells visited by sequential axis steps. Include only its touching boxes.
            if ((x ? 1 : 0) + (y ? 1 : 0) + (z ? 1 : 0) > 1)
            {
                var contact = new VoxelIndex(x ? ContactIndex(_grid._x, _voxel.X, _stepX) : _voxel.X,
                    y ? ContactIndex(_grid._y, _voxel.Y, _stepY) : _voxel.Y,
                    z ? ContactIndex(_grid._z, _voxel.Z, _stepZ) : _voxel.Z);
                if (contact != _voxel)
                    Collect(contact, batch, maximumDistance, next);
            }

            if (z)
            {
                _voxel = _voxel with { Z = _voxel.Z + _stepZ };
                HasExited = (uint)_voxel.Z >= (uint)_grid.Dimensions.Z;
                if (!HasExited)
                    _nextZ = NextPlane(_grid._z, _voxel.Z, _origin.Z, _direction.Z, _stepZ);
            }
            else if (y)
            {
                _voxel = _voxel with { Y = _voxel.Y + _stepY };
                HasExited = (uint)_voxel.Y >= (uint)_grid.Dimensions.Y;
                if (!HasExited)
                    _nextY = NextPlane(_grid._y, _voxel.Y, _origin.Y, _direction.Y, _stepY);
            }
            else
            {
                _voxel = _voxel with { X = _voxel.X + _stepX };
                HasExited = (uint)_voxel.X >= (uint)_grid.Dimensions.X;
                if (!HasExited)
                    _nextX = NextPlane(_grid._x, _voxel.X, _origin.X, _direction.X, _stepX);
            }
        }

        private static double NextPlane(GridAxis axis, int index, double origin, double direction, int step) =>
            step == 0 ? double.PositiveInfinity : (axis.Plane(step > 0 ? index + 1 : index) - origin) / direction;

        private static int ContactIndex(GridAxis axis, int index, int step) =>
            axis.IndexOf(axis.Plane(step > 0 ? index + 1 : index));
    }
}
