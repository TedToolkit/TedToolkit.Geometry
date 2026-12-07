// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts uniform voxel layout and element registration in geom/grid.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Zero-based coordinates of a cell in a three-dimensional voxel grid.</summary>
/// <param name="X">The X index.</param>
/// <param name="Y">The Y index.</param>
/// <param name="Z">The Z index.</param>
public readonly record struct VoxelIndex(int X, int Y, int Z);

/// <summary>A payload registered in a grid by its finite axis-aligned bounds.</summary>
/// <param name="Bounds">The bounds of the payload in model space.</param>
/// <param name="Value">The payload returned by a query.</param>
/// <typeparam name="T">The type of the indexed data.</typeparam>
public readonly record struct VoxelGridElement<T>(Bounds3d Bounds, T Value);

/// <summary>An immutable uniform voxel index for bounded spatial elements.</summary>
/// <typeparam name="T">The type of the indexed data.</typeparam>
public sealed partial class VoxelGrid3d<T>
{
    private const int VoxelStorageLimit = 1 << 30;
    private const double IndexTolerance = 1e-12;
    private readonly GridAxis _x;
    private readonly GridAxis _y;
    private readonly GridAxis _z;
    private readonly VoxelGridElement<T>[] _elements;
    private readonly List<int>?[] _voxels;

    /// <summary>Creates a grid and registers the elements in input order.</summary>
    /// <param name="bounds">A finite box with a positive extent along each axis.</param>
    /// <param name="xCount">The positive number of cells along X.</param>
    /// <param name="yCount">The positive number of cells along Y.</param>
    /// <param name="zCount">The positive number of cells along Z.</param>
    /// <param name="elements">The finite bounds and payloads to register. Their entries are copied.</param>
    /// <exception cref="ArgumentOutOfRangeException">An axis count is nonpositive or the grid exceeds its voxel storage limit.</exception>
    /// <exception cref="ArgumentException">The grid bounds or an element's bounds are invalid.</exception>
    public VoxelGrid3d(Bounds3d bounds, int xCount, int yCount, int zCount, ReadOnlySpan<VoxelGridElement<T>> elements = default)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(xCount);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(yCount);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(zCount);
        ValidateBounds(bounds, nameof(bounds));
        var size = bounds.Size;
        if (!bounds.HasPositiveVolume || !size.IsFinite)
            throw new ArgumentException("Grid bounds must have finite positive axis lengths.", nameof(bounds));
        var maximumCells = Math.Min(Array.MaxLength, VoxelStorageLimit / IntPtr.Size);
        if ((long)xCount * yCount > maximumCells / zCount)
            throw new ArgumentOutOfRangeException(nameof(zCount), "The voxel counts together exceed the storage limit.");

        Bounds = bounds;
        Dimensions = new(xCount, yCount, zCount);
        var min = bounds.Min;
        var max = bounds.Max;
        _x = new(min.X, max.X, xCount);
        _y = new(min.Y, max.Y, yCount);
        _z = new(min.Z, max.Z, zCount);
        CellSize = new(_x.CellSize, _y.CellSize, _z.CellSize);
        if (CellSize.X == 0 || CellSize.Y == 0 || CellSize.Z == 0)
            throw new ArgumentException("The cell size must be representable along each axis.", nameof(bounds));

        foreach (var element in elements)
            ValidateBounds(element.Bounds, nameof(elements));
        _elements = elements.ToArray();
        _voxels = new List<int>?[xCount * yCount * zCount];
        for (var index = 0; index < _elements.Length; index++)
            foreach (var voxel in EnumerateVoxels(_elements[index].Bounds))
                (_voxels[Flatten(voxel)] ??= []).Add(index);
    }

    /// <summary>Gets the box covered by the grid.</summary>
    public Bounds3d Bounds { get; }

    /// <summary>Gets the number of cells along each grid axis.</summary>
    public VoxelIndex Dimensions { get; }

    /// <summary>Gets the nominal cell length along each axis.</summary>
    public Vector3d CellSize { get; }

    /// <summary>Gets the registered elements in their original order.</summary>
    public ReadOnlySpan<VoxelGridElement<T>> Elements => _elements;

    /// <summary>Gets the containing cell, or the nearest cell when the position is outside the grid.</summary>
    /// <param name="point">A finite position in model space.</param>
    /// <param name="outside">Whether the position is strictly outside the grid box.</param>
    /// <exception cref="ArgumentException">The position is nonfinite.</exception>
    public VoxelIndex GetVoxelIndex(Point3d point, out bool outside)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite point is required.", nameof(point));
        outside = !Bounds.Contains(point);
        return Locate(point);
    }

    /// <summary>Gets the finite bounds of a cell in the grid.</summary>
    /// <param name="voxel">The cell index.</param>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the grid.</exception>
    public Bounds3d GetVoxelBounds(VoxelIndex voxel)
    {
        ValidateIndex(voxel);
        return BoundsAt(voxel);
    }

    /// <summary>Enumerates the cells between the clamped cells of the box's two corners.</summary>
    /// <param name="bounds">A finite box with ordered endpoints, including point and planar boxes.</param>
    /// <returns>Cells with X outermost and Z innermost, including both corner cells.</returns>
    /// <exception cref="ArgumentException">The box is invalid or unbounded.</exception>
    public IEnumerable<VoxelIndex> EnumerateVoxels(Bounds3d bounds)
    {
        ValidateBounds(bounds, nameof(bounds));
        return EnumerateBetween(Locate(bounds.Min), Locate(bounds.Max));

        static IEnumerable<VoxelIndex> EnumerateBetween(VoxelIndex min, VoxelIndex max)
        {
            for (var x = min.X; x <= max.X; x++)
            for (var y = min.Y; y <= max.Y; y++)
            for (var z = min.Z; z <= max.Z; z++)
                yield return new(x, y, z);
        }
    }

    /// <summary>Gets the input-order indices of all elements registered in a cell.</summary>
    /// <param name="voxel">The cell index.</param>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the grid.</exception>
    public ReadOnlySpan<int> GetElementIndices(VoxelIndex voxel)
    {
        ValidateIndex(voxel);
        return CollectionsMarshal.AsSpan(_voxels[Flatten(voxel)]);
    }

    private bool Contains(VoxelIndex voxel) =>
        (uint)voxel.X < (uint)Dimensions.X && (uint)voxel.Y < (uint)Dimensions.Y && (uint)voxel.Z < (uint)Dimensions.Z;

    private void ValidateIndex(VoxelIndex voxel)
    {
        if (!Contains(voxel))
            throw new ArgumentOutOfRangeException(nameof(voxel));
    }

    private int Flatten(VoxelIndex voxel) => (voxel.X * Dimensions.Y + voxel.Y) * Dimensions.Z + voxel.Z;

    private VoxelIndex Locate(Point3d point) => new(_x.IndexOf(point.X), _y.IndexOf(point.Y), _z.IndexOf(point.Z));

    private Bounds3d BoundsAt(VoxelIndex voxel) =>
        new(_x.Plane(voxel.X), _y.Plane(voxel.Y), _z.Plane(voxel.Z),
            _x.Plane(voxel.X + 1), _y.Plane(voxel.Y + 1), _z.Plane(voxel.Z + 1));

    private static void ValidateBounds(Bounds3d bounds, string parameterName)
    {
        if (!bounds.IsValid || !bounds.IsBounded || !bounds.Min.IsFinite || !bounds.Max.IsFinite)
            throw new ArgumentException("Finite bounds with ordered endpoints are required.", parameterName);
    }

    private readonly record struct GridAxis(double Min, double Max, int Count)
    {
        internal double CellSize { get; } = (Max - Min) / Count;

        internal double Plane(int index) => index == Count ? Max : Min + index * CellSize;

        internal int IndexOf(double value)
        {
            if (value <= Min)
                return 0;
            if (value >= Max)
                return Count - 1;
            var normalized = (value - Min) / (Max - Min);
            if (normalized > 1 - IndexTolerance)
                normalized -= IndexTolerance;
            return Math.Min((int)(normalized * Count), Count - 1);
        }

        internal int EnteringIndex(double value, double direction)
        {
            var index = IndexOf(value);
            // At a shared plane use the cell on the side the ray enters.
            if (direction < 0 && index > 0 && value == Plane(index))
                return index - 1;
            if (direction > 0 && index + 1 < Count && value == Plane(index + 1))
                return index + 1;
            return index;
        }
    }
}
