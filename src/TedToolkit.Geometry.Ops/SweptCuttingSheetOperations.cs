// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the record seam in SolidCore's solidcore-ops/src/curve_sweep.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Builds geometry for cutting sheets from portable curve data.</summary>
public static class SweptCuttingSheetOperations
{
    /// <summary>Sweeps a portable segment to a strip with its normal on the left of the cut.</summary>
    /// <param name="segment">The portable segment and its traversal order.</param>
    /// <param name="direction">The direction along which to sweep.</param>
    /// <param name="strip">The plane strip on success.</param>
    /// <exception cref="ArgumentNullException">The segment is null.</exception>
    public static bool TryCreateLineStrip(SegmentRecord segment, Coordinate3 direction, out SweptLineStrip3d strip)
    {
        ArgumentNullException.ThrowIfNull(segment);
        return SweptCuttingSheet3d.TryCreateLineStrip(new(Read(segment.Start), Read(segment.End)), ReadVector(direction), out strip);
    }

    /// <summary>Sweeps an arc of a portable circle to a cylindrical strip when the arc axis and sweep are parallel.</summary>
    /// <param name="circle">The portable circle and its oriented frame.</param>
    /// <param name="startAngleRadians">The starting angle in the circle's chart.</param>
    /// <param name="endAngleRadians">The ending angle in the circle's chart, which may precede the start.</param>
    /// <param name="direction">The sweep direction.</param>
    /// <param name="strip">The cylindrical strip on success.</param>
    /// <exception cref="ArgumentNullException">The circle is null.</exception>
    public static bool TryCreateArcStrip(CircleRecord circle, double startAngleRadians, double endAngleRadians,
        Coordinate3 direction, out SweptArcStrip3d strip)
    {
        strip = default;
        var low = Math.Min(startAngleRadians, endAngleRadians);
        var high = Math.Max(startAngleRadians, endAngleRadians);
        if (!CurveConverter.TryToCircularArc(circle, low, high, out var arc))
            return false;
        var reversed = endAngleRadians < startAngleRadians;
        var start = arc.Circle.Evaluate(reversed ? arc.EndAngleRadians : arc.StartAngleRadians);
        var angle = arc.EndAngleRadians - arc.StartAngleRadians;
        return SweptCuttingSheet3d.TryCreateArcStrip(start, arc.Circle.Frame.Origin, arc.Circle.Frame.ZAxis,
            reversed ? -angle : angle, ReadVector(direction), out strip);
    }

    /// <summary>Sweeps portable homogeneous Bézier controls into an exact portable spline surface.</summary>
    /// <param name="controls">The positive-weight controls of one Bézier span.</param>
    /// <param name="direction">The direction along which to sweep.</param>
    /// <param name="bounds">The box that the sheet spans along the sweep.</param>
    /// <param name="surface">The surface record on success, with U along the sweep and V along the input curve.</param>
    public static bool TryCreateBezierSheet(ReadOnlySpan<HomogeneousCoordinate3> controls, Coordinate3 direction, Bounds3d bounds,
        [NotNullWhen(true)] out HomogeneousSplineSurfaceRecord? surface)
    {
        surface = null;
        var kernelControls = new HomogeneousPoint3d[controls.Length];
        for (var i = 0; i < controls.Length; i++)
            kernelControls[i] = new(ReadVector(controls[i].Numerator), controls[i].Weight);
        if (!SweptCuttingSheet3d.TryCreateBezierSheet(kernelControls, ReadVector(direction), bounds, out var sheet))
            return false;
        surface = (HomogeneousSplineSurfaceRecord)SurfaceConverter.ToRecord(sheet);
        return true;
    }
}
