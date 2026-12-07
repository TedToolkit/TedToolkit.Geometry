// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/form_transform.rs and form_guide_curves.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Edits portable control coordinates and extracts exact guide geometry.</summary>
public static class FormEditingOperations
{
    /// <summary>Translates a portable point along a weighted spatial displacement.</summary>
    public static Coordinate3 Translate(Coordinate3 point, Coordinate3 displacement, double weight) =>
        Write(FormControlTransform3d.Translate(Read(point), ReadVector(displacement), weight));

    /// <summary>Rotates a portable point around its pivot by the weighted angle in radians.</summary>
    public static bool TryRotate(Coordinate3 point, Coordinate3 pivot, Coordinate3 axis, double radians, double weight,
        out Coordinate3 result)
    {
        var success = FormControlTransform3d.TryRotate(Read(point), Read(pivot), ReadVector(axis), radians, weight, out var moved);
        result = Write(moved);
        return success;
    }

    /// <summary>Scales a portable point with weighted factors in the supplied frame.</summary>
    public static Coordinate3 Scale(Coordinate3 point, Coordinate3 pivot, FormTransformAxesRecord axes, Coordinate3 factors, double weight) =>
        Write(FormControlTransform3d.Scale(Read(point), Read(pivot), ReadAxes(axes), ReadVector(factors), weight));

    /// <summary>Applies weighted scale, then fixed X, Y and Z turns, then translation in one frame.</summary>
    public static bool TryTransform(Coordinate3 point, Coordinate3 pivot, FormTransformAxesRecord axes,
        Coordinate3 translation, Coordinate3 radians, Coordinate3 factors, double weight, out Coordinate3 result)
    {
        var success = FormControlTransform3d.TryApply(Read(point), Read(pivot), ReadAxes(axes), ReadVector(translation),
            ReadVector(radians), ReadVector(factors), weight, out var moved);
        result = Write(moved);
        return success;
    }

    /// <summary>Measures a portable displacement along the ordered frame axes.</summary>
    public static (double Length, Coordinate3 Components) MeasureTranslation(Coordinate3 displacement, FormTransformAxesRecord axes)
    {
        var (length, components) = FormControlTransform3d.MeasureTranslation(ReadVector(displacement), ReadAxes(axes));
        return (length, Write(components));
    }

    /// <summary>Derives scale factors along the three supplied axes.</summary>
    public static Coordinate3 GetScaleFactors(Coordinate3 displacement, double referenceLength, FormTransformAxesRecord axes) =>
        Write(FormControlTransform3d.GetScaleFactors(ReadVector(displacement), referenceLength, ReadAxes(axes)));

    /// <summary>Derives a uniform scale factor along the sum of the supplied directions.</summary>
    public static double GetUniformScaleFactor(Coordinate3 displacement, double referenceLength, Coordinate3 xAxis, Coordinate3 yAxis) =>
        FormControlTransform3d.GetUniformScaleFactor(ReadVector(displacement), referenceLength, ReadVector(xAxis), ReadVector(yAxis));

    /// <summary>Constructs portable plane axes perpendicular to the normal and oriented by the preferred X direction.</summary>
    public static bool TryGetPlaneAxes(Coordinate3 normal, Coordinate3 preferredX, out (Coordinate3 X, Coordinate3 Y) axes)
    {
        var success = FormControlTransform3d.TryGetPlaneAxes(ReadVector(normal), ReadVector(preferredX), out var frame);
        axes = (Write(frame.X), Write(frame.Y));
        return success;
    }

    /// <summary>Rounds a portable displacement to an axis or orthogonal plane in increments of a positive step.</summary>
    public static bool TryQuantizeDisplacement(Coordinate3 displacement, double step, Coordinate3 firstAxis,
        Coordinate3? secondAxis, out Coordinate3 result)
    {
        result = default;
        var first = ReadVector(firstAxis);
        var valid = secondAxis is { } second
            ? FormDisplacementFrame3d.TryCreatePlane(first, ReadVector(second), out var frame)
            : FormDisplacementFrame3d.TryCreateAxis(first, out frame);
        if (!valid || !frame.TryQuantize(ReadVector(displacement), step, out var snapped))
            return false;
        result = Write(snapped);
        return true;
    }

    /// <summary>Gets the editable, unlocked control weights by distance along logical edges.</summary>
    public static FormControlWeightStatus GetWeights(ReadOnlySpan<Coordinate3> points, ReadOnlySpan<ImmutableArray<int>> faces,
        ReadOnlySpan<int> selected, ReadOnlySpan<int> editable, ReadOnlySpan<int> locked, double radius,
        FormControlFalloff falloff, out ImmutableArray<FormControlWeight> weights)
    {
        weights = [];
        if (!FormControlInfluence3d.WithinLimits(points.Length, faces))
            return FormControlWeightStatus.LimitExceeded;
        var controls = new Point3d[points.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = Read(points[i]);
        return FormControlInfluence3d.GetWeights(controls, faces, selected, editable, locked, radius, falloff, out weights);
    }

    /// <summary>Restricts a portable exact curve and retains the spline-form intervals and homogeneous controls.</summary>
    public static bool TryExtractGuide(CurveRecord source, TrimIntervalRecord interval, ref int remainingWork,
        out ImmutableArray<FormGuideBezierSpanRecord> spans)
    {
        ArgumentNullException.ThrowIfNull(source);
        spans = [];
        if (!HasSupportedSource(source) || !(double.IsFinite(interval.Start) && double.IsFinite(interval.End) &&
                                                interval.Start < interval.End))
            return false;
        ICurve3d curve;
        try
        {
            curve = CurveConverter.ToKernel(source);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
        if (!FormGuideCurves3d.TryExtract(curve, new(interval.Start, interval.End), ref remainingWork, out var pieces))
            return false;
        spans = [.. pieces.Select(piece => new FormGuideBezierSpanRecord(new(piece.Interval.Min, piece.Interval.Max),
            Write(piece.Controls.AsSpan())))];
        return true;
    }

    private static bool HasSupportedSource(CurveRecord curve) => curve switch
    {
        SegmentRecord or CircleRecord or EllipseRecord => true,
        SplineCurveRecord spline => !spline.Controls.IsDefault && !spline.Knots.IsDefault &&
            WithinGuideLimits(spline.Controls.Length, spline.Knots.Length),
        HomogeneousSplineCurveRecord spline => !spline.Controls.IsDefault && !spline.Knots.IsDefault &&
            WithinGuideLimits(spline.Controls.Length, spline.Knots.Length),
        PolylineRecord polyline => !polyline.Points.IsDefault && polyline.Points.Length is >= 2 and <= FormGuideCurves3d.MaximumControls,
        _ => false,
    };

    private static bool WithinGuideLimits(int controls, int knots) =>
        controls <= FormGuideCurves3d.MaximumControls && knots <= FormGuideCurves3d.MaximumControls;

    private static FormTransformAxes3d ReadAxes(FormTransformAxesRecord axes) => new(ReadVector(axes.X), ReadVector(axes.Y), ReadVector(axes.Z));
}
