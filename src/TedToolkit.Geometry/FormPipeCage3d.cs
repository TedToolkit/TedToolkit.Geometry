// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_pipe/sweep.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A swept pipe cage with its initial and final section rings.</summary>
/// <param name="Cage">The generated oriented quad cage.</param>
/// <param name="StartRing">The first ring's control indices in section order.</param>
/// <param name="EndRing">The last ring's control indices in section order.</param>
/// <param name="StartTangent">The first unit tangent in the sweep direction.</param>
/// <param name="EndTangent">The last unit tangent in the sweep direction.</param>
public sealed record FormPipeSweep3d(FormControlCage3d Cage, ImmutableArray<int> StartRing, ImmutableArray<int> EndRing,
    Vector3d StartTangent, Vector3d EndTangent);

/// <summary>Constructs swept pipe cages and joins existing branch rings.</summary>
public static partial class FormPipeCage3d
{
    /// <summary>Builds a rotation-minimizing tube cage along an ordered path.</summary>
    /// <param name="path">Two through 4,096 bounded points. A closed path repeats its starting point at the end.</param>
    /// <param name="radius">The tube radius, from 0.05 through 5,000 model units.</param>
    /// <param name="sectionDensity">The section density from one through twelve. Each ring contains eight times this number of controls.</param>
    /// <param name="sweep">The oriented cage, ring indices, and tangents on success.</param>
    /// <param name="closed">Whether to close the sweep and distribute frame twist around its loop.</param>
    /// <param name="capStart">Whether to cap the first ring of an open sweep.</param>
    /// <param name="capEnd">Whether to cap the last ring of an open sweep.</param>
    /// <returns>True for a path with usable tangents and a result inside the cage budgets.</returns>
    public static bool TrySweep(ReadOnlySpan<Point3d> path, double radius, int sectionDensity,
        [NotNullWhen(true)] out FormPipeSweep3d? sweep, bool closed = false, bool capStart = true, bool capEnd = true)
    {
        sweep = null;
        if (sectionDensity is < 1 or > 12 || radius is not (>= .05 and <= 5_000) || path.Length is < 2 or > 4096)
            return false;
        foreach (var point in path)
            if (!(Math.Sqrt(point.OffsetFrom(default).LengthSquared) <= 100_000))
                return false;
        if (closed)
        {
            if (path.Length < 4 || path[^1].OffsetFrom(path[0]).Length > FormPipePaths3d.JoinTolerance)
                return false;
            path = path[..^1];
            capStart = false;
            capEnd = false;
        }
        var sides = 8 * sectionDensity;
        var caps = (capStart ? 1 : 0) + (capEnd ? 1 : 0);
        var grid = 2 * sectionDensity;
        var layers = closed ? path.Length : path.Length - 1;
        var controlCount = sides * path.Length + caps * (grid - 1) * (grid - 1);
        var faceCount = sides * layers + caps * grid * grid;
        if (controlCount > FormControlCage3d.MaximumControls || faceCount > FormControlCage3d.MaximumFaces ||
            !TryMakeSweepFrames(path, closed, out var frames))
            return false;

        var controls = new List<Point3d>(controlCount);
        var faces = new List<CageQuad>(faceCount);
        for (var i = 0; i < path.Length; i++)
            for (var j = 0; j < sides; j++)
                controls.Add(RingPoint(path[i], frames[i], Math.Tau * j / sides, radius));
        for (var i = 0; i < layers; i++)
        {
            var next = (i + 1) % path.Length;
            for (var j = 0; j < sides; j++)
            {
                var k = (j + 1) % sides;
                faces.Add(new(i * sides + j, i * sides + k, next * sides + k, next * sides + j));
            }
        }
        var start = ImmutableArray.CreateRange(Enumerable.Range(0, sides));
        var end = ImmutableArray.CreateRange(Enumerable.Range((path.Length - 1) * sides, sides));
        if (capStart)
            AddCap(controls, faces, path[0], frames[0], radius, sectionDensity, start.AsSpan(), reverse: true);
        if (capEnd)
            AddCap(controls, faces, path[^1], frames[^1], radius, sectionDensity, end.AsSpan(), reverse: false);
        sweep = new(new FormControlCage3d(controls.ToArray(), faces.ToArray()), start, end, frames[0].Tangent, frames[^1].Tangent);
        return true;
    }

    private static bool TryMakeSweepFrames(ReadOnlySpan<Point3d> path, bool closed, out SweepFrame[] frames)
    {
        frames = [];
        var directions = new Vector3d[closed ? path.Length : path.Length - 1];
        for (var i = 0; i < directions.Length; i++)
            if (!FormCurveGeometry3d.TryGetSegmentDirection(path[(i + 1) % path.Length].OffsetFrom(path[i]), out directions[i]))
                return false;
        var tangents = new Vector3d[path.Length];
        tangents[0] = directions[0];
        if (closed && !FormCurveGeometry3d.TryGetSegmentDirection(directions[^1].Add(directions[0]), out tangents[0]))
            return false;
        for (var i = 1; i < directions.Length; i++)
            if (!FormCurveGeometry3d.TryGetSegmentDirection(directions[i - 1].Add(directions[i]), out tangents[i]))
                return false;
        if (!closed)
            tangents[^1] = directions[^1];

        var result = new SweepFrame[path.Length];
        var first = tangents[0];
        var seed = Math.Abs(first.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        if (!FormCurveGeometry3d.TryGetSegmentDirection(first.Cross(seed), out var up))
            return false;
        result[0] = new(up, first.Cross(up), first);
        for (var i = 1; i < tangents.Length; i++)
        {
            var tangent = tangents[i];
            if (!FormControlCage3d.TryTransportFrameDirection(up, tangents[i - 1], tangent, out up))
                return false;
            result[i] = new(up, tangent.Cross(up), tangent);
        }
        if (closed)
        {
            if (!FormControlCage3d.TryTransportFrameDirection(up, tangents[^1], first, out var arrived) ||
                !FormPipePaths3d.TryGetLength(path, out var length))
                return false;
            var firstUp = result[0].U;
            var twist = Math.Atan2(first.Dot(arrived.Cross(firstUp)), arrived.Dot(firstUp));
            var perimeter = length + path[^1].OffsetFrom(path[0]).Length;
            var walked = 0d;
            for (var i = 1; i < result.Length; i++)
            {
                walked += path[i].OffsetFrom(path[i - 1]).Length;
                var frame = result[i];
                var (sin, cos) = Math.SinCos(twist * walked / perimeter);
                var corrected = frame.U.Scale(cos).Add(frame.V.Scale(sin));
                result[i] = new(corrected, frame.Tangent.Cross(corrected), frame.Tangent);
            }
        }
        frames = result;
        return true;
    }

    private static void AddCap(List<Point3d> points, List<CageQuad> faces, Point3d center, SweepFrame frame, double radius,
        int density, ReadOnlySpan<int> ring, bool reverse)
    {
        var size = 2 * density;
        var stride = size + 1;
        var grid = new int[stride * stride];
        for (var j = 0; j <= size; j++)
        for (var i = 0; i <= size; i++)
        {
            var x = i / (double)density - 1;
            var y = j / (double)density - 1;
            var distance = Math.Max(Math.Abs(x), Math.Abs(y));
            var angle = distance > 0 ? FormControlCage3d.GetSquareRingAngle(x / distance, y / distance) : 0;
            int index;
            if (i == 0 || i == size || j == 0 || j == size)
            {
                var wrapped = angle % Math.Tau;
                if (wrapped < 0)
                    wrapped += Math.Tau;
                var slot = (int)Math.Round(wrapped / Math.Tau * ring.Length, MidpointRounding.AwayFromZero);
                index = ring[slot % ring.Length];
            }
            else
            {
                index = points.Count;
                points.Add(RingPoint(center, frame, angle, radius * distance));
            }
            grid[j * stride + i] = index;
        }
        for (var j = 0; j < size; j++)
        for (var i = 0; i < size; i++)
        {
            var index = j * stride + i;
            var (a, b, c, d) = (grid[index], grid[index + 1], grid[index + stride + 1], grid[index + stride]);
            faces.Add(reverse ? new(d, c, b, a) : new(a, b, c, d));
        }
    }

    private static Point3d RingPoint(Point3d center, SweepFrame frame, double angle, double radius)
    {
        var (sin, cos) = Math.SinCos(angle);
        return center.Along(frame.U.Scale(cos).Add(frame.V.Scale(sin)), radius);
    }

    private readonly record struct SweepFrame(Vector3d U, Vector3d V, Vector3d Tangent);
}
