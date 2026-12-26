// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_cage/pull.rs::{raise_ways,raise_direction,raised,crosses_target}.

namespace TedToolkit.Geometry;

public static partial class FormTargetPull
{
    /// <summary>Estimates each control's displacement per millimeter of additional clearance.</summary>
    /// <remarks>Three measurements gather distinct normals near an edge or corner. The nearest
    /// mode follows their bisector. A line step is limited to 20 times the requested raise.</remarks>
    /// <param name="landed">Accepted points and their original line constraints.</param>
    /// <param name="offset">The signed offset that placed the points. Zero selects the outside.</param>
    /// <param name="measure">Measures all positions in order on each pass.</param>
    /// <returns>One vector per control, or null where there is no usable direction.</returns>
    /// <exception cref="ArgumentException">The measurement count differs from the input count.</exception>
    public static Vector3d?[] GetRaiseDirections(ReadOnlySpan<FormPullStart> landed, double offset, FormTargetMeasurement measure)
    {
        ArgumentNullException.ThrowIfNull(measure);
        var side = offset < 0 ? -1d : 1d;
        var batch = new Point3d[landed.Length];
        var known = new PullNormals[landed.Length];
        for (var pass = 0; pass < 3; pass++)
        {
            for (var i = 0; i < batch.Length; i++)
                batch[i] = landed[i].Point.Along(known[i].Sum, side * .01);
            var probes = measure(batch);
            if (probes is null || probes.Length != batch.Length)
                throw new ArgumentException("Return one probe for each landed point.", nameof(measure));
            for (var i = 0; i < probes.Length; i++)
                if (probes[i] is { } probe && SignedDistance(batch[i], probe) is { } distance)
                    known[i].Include(distance.Gradient);
        }

        var directions = new Vector3d?[landed.Length];
        for (var i = 0; i < landed.Length; i++)
        {
            if (Unit(known[i].Sum) is not { } normal)
                continue;
            if (landed[i].Direction is not { } line)
                directions[i] = normal.Scale(side);
            else if (Unit(line) is { } direction)
            {
                var slope = direction.Dot(normal);
                if (Math.Abs(slope) < Grazing)
                    slope = slope < 0 ? -Grazing : Grazing;
                directions[i] = direction.Divide(slope).Scale(side);
            }
        }
        return directions;
    }

    /// <summary>Applies one distance increase per landing, up to the shortest input length.</summary>
    public static Point3d[] Raise(ReadOnlySpan<Point3d> landed, ReadOnlySpan<Vector3d> directions, ReadOnlySpan<double> raises)
    {
        var result = new Point3d[Math.Min(landed.Length, Math.Min(directions.Length, raises.Length))];
        for (var i = 0; i < result.Length; i++)
            result[i] = landed[i].Along(directions[i], raises[i]);
        return result;
    }

    /// <summary>Gets the largest displacement among matching input and output positions, or zero for no pair.</summary>
    public static double LargestMove(ReadOnlySpan<Point3d> before, ReadOnlySpan<Point3d> after)
    {
        var largest = 0d;
        for (var i = 0; i < Math.Min(before.Length, after.Length); i++)
        {
            var length = Math.Sqrt(after[i].OffsetFrom(before[i]).LengthSquared);
            if (length > largest)
                largest = length;
        }
        return largest;
    }

    /// <summary>Tests whether a hit on the forward ray lies strictly between the endpoints, outside both tolerance neighborhoods.</summary>
    /// <remarks>The caller casts the ray from the start in the direction of the finish on the exact target.</remarks>
    public static bool CrossesTarget(Point3d start, Point3d finish, ReadOnlySpan<Point3d> hits, double onTarget)
    {
        var length = Math.Sqrt(finish.OffsetFrom(start).LengthSquared);
        foreach (var hit in hits)
        {
            var along = Math.Sqrt(hit.OffsetFrom(start).LengthSquared);
            if (along > onTarget && along < length - onTarget)
                return true;
        }
        return false;
    }

    // There can be at most three distinct probes. Keep the first two to
    // detect repeated directions before updating the sum in encounter order.
    private struct PullNormals
    {
        private Vector3d? _first;
        private Vector3d? _second;
        internal Vector3d Sum { get; private set; }

        internal void Include(Vector3d normal)
        {
            if (_first is { } a && !(a.Dot(normal) < .99) || _second is { } b && !(b.Dot(normal) < .99))
                return;
            if (_first is null)
                _first = normal;
            else
                _second = normal;
            Sum = Sum.Add(normal);
        }
    }
}
