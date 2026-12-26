// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p2.rs::cache_coin_vertices and geom/hash_table.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A pair of vertices with overlapping tolerance zones in the healing scan.</summary>
/// <param name="First">The first vertex visited, which is the proposed survivor.</param>
/// <param name="Second">The second vertex visited.</param>
/// <param name="Distance">The measured distance in model units.</param>
public readonly record struct BrepCoincidentVertexPair(BrepVertexId First, BrepVertexId Second, double Distance);

/// <summary>The vertex pairs and gap distribution found in a complete snapshot scan.</summary>
/// <param name="Pairs">Unique pairs in the order used for healing.</param>
/// <param name="GapHistogram">The eleven buckets of distances compared. A pair visited in several voxels contributes once per voxel.</param>
public sealed record BrepVertexCoincidenceAnalysis(ImmutableArray<BrepCoincidentVertexPair> Pairs, ImmutableArray<long> GapHistogram);

public sealed partial class Brep
{
    /// <summary>Finds coincident vertices in the initial healing voxel scan.</summary>
    /// <param name="cancellationToken">Cancels registration and pair comparisons.</param>
    /// <returns>Candidate pairs and gap counts in the traversal order used by SolidCore.</returns>
    /// <remarks>Two vertices are candidates when they share a voxel and their distance is strictly less than the sum of their stored tolerances.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepVertexCoincidenceAnalysis FindHealingVertexCoincidences(CancellationToken cancellationToken = default)
    {
        const int cells = 12;
        var histogram = new long[11];
        var pairs = ImmutableArray.CreateBuilder<BrepCoincidentVertexPair>();
        cancellationToken.ThrowIfCancellationRequested();
        if (_vertices.Length == 0)
            return new([], ImmutableArray.CreateRange(histogram));

        var bounds = new Bounds3d(_vertices[0].Point);
        foreach (var vertex in _vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bounds = bounds.Include(vertex.Point);
        }
        var size = bounds.Size;
        var cell = new Vector3d(size.X / cells, size.Y / cells, size.Z / cells);
        var used = new List<List<int>>();
        var buckets = new List<int>?[cells * cells * cells];
        for (var index = 0; index < _vertices.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = _vertices[index];
            var x = Locate(vertex.Point.X, bounds.Min.X, cell.X);
            var y = Locate(vertex.Point.Y, bounds.Min.Y, cell.Y);
            var z = Locate(vertex.Point.Z, bounds.Min.Z, cell.Z);
            var bucket = (z * cells + y) * cells + x;
            Place(bucket, index);
            PlaceNeighbor(vertex.Point.X, bounds.Min.X, cell.X, x, 1, bucket, index);
            PlaceNeighbor(vertex.Point.Y, bounds.Min.Y, cell.Y, y, cells, bucket, index);
            PlaceNeighbor(vertex.Point.Z, bounds.Min.Z, cell.Z, z, cells * cells, bucket, index);
        }

        var seen = new HashSet<(int, int)>();
        for (var k = used.Count - 1; k >= 0; k--)
        {
            var items = used[k];
            // New items are inserted immediately after the head in the native table.
            for (var i = items.Count; i > 1; i--)
            {
                var firstId = items[i == items.Count ? 0 : i];
                var first = _vertices[firstId];
                for (var j = i - 1; j > 0; j--)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var secondId = items[j];
                    var second = _vertices[secondId];
                    var squared = first.Point.OffsetFrom(second.Point).LengthSquared;
                    var distance = Math.Sqrt(squared);
                    histogram[HealingGapBucket(distance)]++;
                    var limit = first.Tolerance + second.Tolerance;
                    if (squared < limit * limit && seen.Add((Math.Min(firstId, secondId), Math.Max(firstId, secondId))))
                        pairs.Add(new(new(firstId), new(secondId), distance));
                }
            }
        }
        return new(pairs.ToImmutable(), ImmutableArray.CreateRange(histogram));

        static int Locate(double coordinate, double minimum, double width)
        {
            // hash_table.rs::map_point_to_voxel clamps before conversion. On a flat
            // axis the quotient is NaN and Rust's max selects the numeric operand.
            var index = double.MaxNumber((coordinate - minimum) / width, 0);
            return index < cells ? (int)index : cells - 1;
        }

        void Place(int bucket, int vertex)
        {
            if (buckets[bucket] is not { } items)
            {
                buckets[bucket] = items = [];
                used.Add(items);
            }
            items.Add(vertex);
        }

        void PlaceNeighbor(double coordinate, double minimum, double width, int index, int stride, int bucket, int vertex)
        {
            var zone = _vertices[vertex].Tolerance;
            if (Math.Abs(coordinate - (minimum + index * width)) <= zone)
            {
                if (index > 0)
                    Place(bucket - stride, vertex);
            }
            else if (index < cells - 1 && Math.Abs(coordinate - (minimum + (index + 1) * width)) <= zone)
                Place(bucket + stride, vertex);
        }
    }
}
