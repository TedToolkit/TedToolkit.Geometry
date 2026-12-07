// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_pipe.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>One sampled pipe path with its direction in a chain.</summary>
/// <param name="Points">The ordered authored samples.</param>
/// <param name="Forward">Whether to traverse the authored order.</param>
public readonly record struct DirectedFormPipePath(ReadOnlyMemory<Point3d> Points, bool Forward = true);

/// <summary>One outward branch chord for junction clearance.</summary>
/// <param name="Chord">The chord directed away from the junction.</param>
/// <param name="Diameter">The branch diameter.</param>
public readonly record struct PipeBranchChord(LineSegment3d Chord, double Diameter);

/// <summary>The end of an oriented source path.</summary>
public enum FormPipePathEnd
{
    /// <summary>The first sampled endpoint.</summary>
    Start,
    /// <summary>The last sampled endpoint.</summary>
    End,
}

/// <summary>A pipe network's canonical points and endpoint connectivity.</summary>
/// <param name="Paths">The cleaned paths in source order.</param>
/// <param name="Nodes">Canonical endpoint positions in first-seen order.</param>
/// <param name="EndpointNodes">The start and end node indices for each path.</param>
public sealed record FormPipeNetwork3d(ImmutableArray<ImmutableArray<Point3d>> Paths, ImmutableArray<Point3d> Nodes,
    ImmutableArray<(int Start, int End)> EndpointNodes);

/// <summary>Prepares and measures sampled form-pipe paths and junction clearances.</summary>
public static class FormPipePaths3d
{
    /// <summary>The maximum total number of authored samples in a network.</summary>
    public const int MaximumPathSamples = 32_768;
    /// <summary>The maximum number of source paths.</summary>
    public const int MaximumPaths = 128;
    /// <summary>The distance within which path endpoints share a node.</summary>
    public const double JoinTolerance = 1e-7;

    /// <summary>Deduplicates consecutive points and clusters path endpoints in source order.</summary>
    /// <param name="paths">One through 128 ordered paths, totaling at most 32,768 bounded samples.</param>
    /// <param name="network">The cleaned geometry and canonical endpoint connectivity on success.</param>
    public static bool TryPrepareNetwork(ReadOnlySpan<ReadOnlyMemory<Point3d>> paths,
        [NotNullWhen(true)] out FormPipeNetwork3d? network)
    {
        network = null;
        if (paths.Length is < 1 or > MaximumPaths)
            return false;
        var total = 0;
        foreach (var path in paths)
        {
            if (path.Length < 2 || path.Length > MaximumPathSamples - total)
                return false;
            total += path.Length;
        }

        var cleaned = ImmutableArray.CreateBuilder<ImmutableArray<Point3d>>(paths.Length);
        var nodes = new List<Point3d>(2 * paths.Length);
        var ends = ImmutableArray.CreateBuilder<(int Start, int End)>(paths.Length);
        foreach (var path in paths)
        {
            var retained = new List<Point3d>(path.Length);
            foreach (var point in path.Span)
            {
                if (!(point.OffsetFrom(default).Length <= 100_000))
                    return false;
                if (retained.Count == 0 || point.OffsetFrom(retained[^1]).Length > 1e-10)
                    retained.Add(point);
            }
            var points = retained.ToArray();
            if (!TryGetLength(points, out var length) || length < JoinTolerance)
                return false;
            var first = GetNodeIndex(nodes, points[0]);
            var last = GetNodeIndex(nodes, points[^1]);
            points[0] = nodes[first];
            points[^1] = nodes[last];
            ends.Add((first, last));
            cleaned.Add(ImmutableCollectionsMarshal.AsImmutableArray(points));
        }
        network = new(cleaned.MoveToImmutable(), [.. nodes], ends.MoveToImmutable());
        return true;
    }

    /// <summary>Orients an existing tangent away from a junction without changing its magnitude.</summary>
    public static bool TryOrientPortTangent(Vector3d tangent, FormPipePathEnd end, out Vector3d outward)
    {
        outward = default;
        if (end is not (FormPipePathEnd.Start or FormPipePathEnd.End) || !tangent.IsFinite || tangent.Length < 1e-12)
            return false;
        outward = end == FormPipePathEnd.Start ? tangent : tangent.Scale(-1);
        return true;
    }

    /// <summary>Checks whether a junction's branch count fits its geometry limit.</summary>
    public static bool SupportsBranchCount(int count) => count is >= 0 and <= 6;

    /// <summary>Measures an ordered path by summing its consecutive chord lengths.</summary>
    /// <returns>True for two through 32,768 samples with a finite total length.</returns>
    public static bool TryGetLength(ReadOnlySpan<Point3d> points, out double length)
    {
        length = default;
        if (points.Length is < 2 or > MaximumPathSamples)
            return false;
        var total = 0d;
        for (var i = 1; i < points.Length; i++)
            total += points[i].OffsetFrom(points[i - 1]).Length;
        if (!double.IsFinite(total))
            return false;
        length = total;
        return true;
    }

    /// <summary>Trims a path by distances measured inward from its two ends.</summary>
    /// <param name="points">The ordered source samples.</param>
    /// <param name="fromStart">The finite nonnegative distance discarded from the start.</param>
    /// <param name="fromEnd">The finite nonnegative distance discarded from the end.</param>
    /// <param name="trimmed">The retained ordered points with interpolated endpoints, on success.</param>
    /// <returns>True if the distances discard under 90 percent of the path length.</returns>
    public static bool TryTrim(ReadOnlySpan<Point3d> points, double fromStart, double fromEnd, out Point3d[] trimmed)
    {
        trimmed = [];
        if (!(fromStart >= 0 && fromEnd >= 0 && double.IsFinite(fromStart + fromEnd)) ||
            !TryGetLength(points, out var total) || fromStart + fromEnd >= total * .9)
            return false;
        var result = new List<Point3d> { AtLength(points, fromStart) };
        var walked = 0d;
        var end = total - fromEnd;
        for (var i = 1; i < points.Length; i++)
        {
            walked += points[i].OffsetFrom(points[i - 1]).Length;
            if (walked > fromStart + 1e-9 && walked < end - 1e-9)
                result.Add(points[i]);
        }
        result.Add(AtLength(points, end));
        trimmed = result.ToArray();
        return true;
    }

    /// <summary>Samples an ordered, oriented chain by distributing intervals according to arc length.</summary>
    /// <param name="paths">One through 128 directed paths in chain order.</param>
    /// <param name="averageIntervals">The requested average interval count per path, from one through twenty.</param>
    /// <param name="minimumIntervals">The optional minimum chain interval count, from zero through three.</param>
    /// <param name="samples">The ordered samples on success. A later path omits its shared starting sample.</param>
    /// <remarks>Every input path gets at least one interval. Equal subdivision widths prefer the earlier source.</remarks>
    public static bool TrySample(ReadOnlySpan<DirectedFormPipePath> paths, int averageIntervals, int minimumIntervals,
        out Point3d[] samples)
    {
        samples = [];
        if (paths.Length is < 1 or > MaximumPaths || averageIntervals is < 1 or > 20 || minimumIntervals is < 0 or > 3)
            return false;
        Span<double> lengths = stackalloc double[paths.Length];
        Span<int> counts = stackalloc int[paths.Length];
        counts.Fill(1);
        var pathSamples = 0;
        var chainLength = 0d;
        for (var i = 0; i < paths.Length; i++)
        {
            var points = paths[i].Points;
            if (points.Length > MaximumPathSamples - pathSamples || !TryGetLength(points.Span, out lengths[i]))
                return false;
            pathSamples += points.Length;
            chainLength += lengths[i];
        }
        if (!(chainLength > JoinTolerance && double.IsFinite(chainLength)))
            return false;
        var target = Math.Max(averageIntervals * paths.Length, minimumIntervals);
        for (var i = paths.Length; i < target; i++)
        {
            var best = 0;
            var width = lengths[0] / counts[0];
            for (var j = 1; j < paths.Length; j++)
            {
                var candidateWidth = lengths[j] / counts[j];
                if (candidateWidth > width)
                {
                    best = j;
                    width = candidateWidth;
                }
            }
            counts[best]++;
        }
        var result = new Point3d[target + 1];
        var index = 0;
        for (var i = 0; i < paths.Length; i++)
        {
            var path = paths[i];
            for (var j = index == 0 ? 0 : 1; j <= counts[i]; j++)
            {
                var fraction = j / (double)counts[i];
                var length = (path.Forward ? fraction : 1 - fraction) * lengths[i];
                result[index++] = AtLength(path.Points.Span, length);
            }
        }
        samples = result;
        return true;
    }

    /// <summary>Computes the clearance for outward junction chords and their branch diameters.</summary>
    /// <returns>True when at most six branches have finite directions and no pair meets below the ten-degree limit.</returns>
    public static bool TryGetJunctionClearance(ReadOnlySpan<PipeBranchChord> branches, out double clearance)
    {
        clearance = default;
        if (!SupportsBranchCount(branches.Length))
            return false;
        Span<Vector3d> directions = stackalloc Vector3d[branches.Length];
        var result = 0d;
        for (var i = 0; i < branches.Length; i++)
        {
            var (chord, diameter) = branches[i];
            var vector = chord.End.OffsetFrom(chord.Start);
            var length = vector.Length;
            if (!(length > 1e-9 && double.IsFinite(length)) || diameter is not (>= .1 and <= 10_000))
                return false;
            directions[i] = vector.Divide(length);
            result = Math.Max(result, diameter * 1.1);
        }
        var sine = 1d;
        var angleLimit = Math.Cos(Math.PI / 18);
        for (var i = 0; i < directions.Length; i++)
        for (var j = i + 1; j < directions.Length; j++)
        {
            var dot = Math.Clamp(directions[i].Dot(directions[j]), -1, 1);
            if (dot > angleLimit)
                return false;
            sine = Math.Min(sine, Math.Sqrt((1 - dot) * .5));
        }
        clearance = result * Math.Max(1, .75 / sine);
        return true;
    }

    private static Point3d AtLength(ReadOnlySpan<Point3d> points, double distance)
    {
        for (var i = 1; i < points.Length; i++)
        {
            var step = points[i].OffsetFrom(points[i - 1]);
            var length = step.Length;
            if (distance <= length && length > 0)
                return points[i - 1].Along(step, Math.Clamp(distance / length, 0, 1));
            distance -= length;
        }
        return points[^1];
    }

    private static int GetNodeIndex(List<Point3d> nodes, Point3d point)
    {
        for (var i = 0; i < nodes.Count; i++)
            if (point.OffsetFrom(nodes[i]).Length <= JoinTolerance)
                return i;
        nodes.Add(point);
        return nodes.Count - 1;
    }
}
