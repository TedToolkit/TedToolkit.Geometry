// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the control polygon edit in SolidCore's curve/stretch.rs.

namespace TedToolkit.Geometry;

/// <summary>How selected control points share a drag.</summary>
public enum CurveControlStretch
{
    /// <summary>Uses the relative distance along the control polygon from the pivot to the handle.</summary>
    Linear,
    /// <summary>Moves every selected control point by the whole displacement.</summary>
    Uniform,
}

internal static class CurveControlPolygon
{
    internal static Point3d[] Move(ReadOnlySpan<Point3d> points, int index, Point3d position, int period = 0)
    {
        if (!position.IsFinite)
            throw new ArgumentException("The position must be finite.", nameof(position));
        var primary = CanonicalIndex(index, points.Length, period, nameof(index));
        var result = points.ToArray();
        WriteControl(result, primary, position, period);
        return result;
    }

    internal static Point3d[] Stretch(ReadOnlySpan<Point3d> points, ReadOnlySpan<int> selected, int pivot, int handle,
        Vector3d displacement, CurveControlStretch mode, Vector3d? planeNormal, int period = 0)
    {
        var anchor = CanonicalIndex(pivot, points.Length, period, nameof(pivot));
        var drag = CanonicalIndex(handle, points.Length, period, nameof(handle));
        if (drag == anchor)
            throw new ArgumentException("The handle and pivot must be different controls.", nameof(handle));
        if (!displacement.IsFinite)
            throw new ArgumentException("The displacement must be finite.", nameof(displacement));
        if (mode is not (CurveControlStretch.Linear or CurveControlStretch.Uniform))
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (planeNormal is { } normal)
        {
            if (!normal.TryNormalizeDirection(out var unit))
                throw new ArgumentException("The plane normal must be finite and nonzero.", nameof(planeNormal));
            displacement = displacement.Subtract(unit.Scale(displacement.Dot(unit)));
        }

        var distinct = period == 0 ? points.Length : period;
        var picked = new bool[distinct];
        foreach (var index in selected)
            picked[CanonicalIndex(index, points.Length, period, nameof(selected))] = true;
        var distances = mode == CurveControlStretch.Linear ? PolygonDistances(points[..distinct], anchor) : [];
        var reach = mode == CurveControlStretch.Linear ? distances[drag] : 1d;
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentException("The control polygon has no finite positive length to the handle.", nameof(handle));

        var result = points.ToArray();
        for (var i = 0; i < distinct; i++)
        {
            if (!picked[i])
                continue;
            var share = mode == CurveControlStretch.Linear ? distances[i] / reach : 1;
            var position = points[i].Along(displacement, share);
            if (!position.IsFinite)
                throw new ArgumentException("The drag would create a nonfinite control.", nameof(displacement));
            WriteControl(result, i, position, period);
        }
        return result;
    }

    private static double[] PolygonDistances(ReadOnlySpan<Point3d> points, int pivot)
    {
        var distances = new double[points.Length];
        for (var i = pivot + 1; i < points.Length; i++)
            distances[i] = distances[i - 1] + points[i].OffsetFrom(points[i - 1]).Length;
        for (var i = pivot - 1; i >= 0; i--)
            distances[i] = distances[i + 1] + points[i].OffsetFrom(points[i + 1]).Length;
        return distances;
    }

    private static int CanonicalIndex(int index, int count, int period, string argument)
    {
        if ((uint)index >= count)
            throw new ArgumentOutOfRangeException(argument, "The index does not identify a control point.");
        return period == 0 ? index : index % period;
    }

    private static void WriteControl(Point3d[] points, int index, Point3d value, int period)
    {
        points[index] = value;
        while (period > 0 && index < points.Length - period)
        {
            index += period;
            points[index] = value;
        }
    }
}
