// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable workflows in solidcore-ops/src/conic_projection.rs and spline_projection.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The portable projected spline and its optional complete linear or point image.</summary>
/// <param name="Spline">The spline in target plane coordinates, retaining the source spline's parameter domain.</param>
/// <param name="LinearExtent">The complete linear extent when one was established within projection roundoff.</param>
public sealed record ProjectedPlanarSpline(UvCurveRecord Spline, PlanarLinearExtent? LinearExtent);

public static partial class CurveOperations
{
    /// <summary>Reports how the source sketch plane projects onto the target plane.</summary>
    /// <param name="source">The source sketch plane with finite coordinates and orthonormal axes.</param>
    /// <param name="target">The target sketch plane with finite coordinates and orthonormal axes.</param>
    /// <returns>The parallel, edge-on, and orientation reversal classifications.</returns>
    /// <exception cref="ArgumentException">Either plane has a nonfinite origin or invalid axes.</exception>
    public static PlaneProjectionOrientationRecord GetProjectionOrientation(SketchPlaneRecord source, SketchPlaneRecord target)
    {
        var result = PlanarSplineOperations.GetProjectionOrientation(FrameConverter.ToKernel(source), FrameConverter.ToKernel(target));
        return new(result.IsParallel, result.IsEdgeOn, result.ReversesOrientation);
    }

    /// <summary>Projects a portable planar spline from one orthonormal frame to another.</summary>
    /// <param name="source">The portable polynomial or positive-weight planar spline.</param>
    /// <param name="sourceFrame">The frame defining the source coordinates.</param>
    /// <param name="targetFrame">The orthonormal target plane frame.</param>
    /// <param name="findLinearExtent">Whether to classify and bound a collapsed line or point image.</param>
    /// <returns>A portable projected spline and its optional complete linear extent.</returns>
    /// <inheritdoc cref="PlanarSplineOperations.ProjectOntoPlane(ICurve2d,Frame3d,Frame3d,bool)" path="/exception"/>
    public static ProjectedPlanarSpline ProjectControlSpline(UvCurveRecord source, Frame3d sourceFrame, Frame3d targetFrame,
        bool findLinearExtent = true)
    {
        var projection = UvCurveConverter.ToKernel(source).ProjectOntoPlane(sourceFrame, targetFrame, findLinearExtent);
        return new(UvCurveConverter.ToRecord(projection.Spline), projection.LinearExtent);
    }

    /// <summary>Partitions a portable clamped planar spline at existing knots to meet a control budget.</summary>
    /// <param name="source">The portable polynomial or positive-weight planar spline.</param>
    /// <param name="maximumControls">The maximum number of controls per piece, at least the degree plus one.</param>
    /// <returns>Exact portable pieces in source order, retaining the original parameter intervals.</returns>
    /// <inheritdoc cref="PlanarSplineOperations.SplitByControlBudget" path="/exception"/>
    public static UvCurveRecord[] SplitControlSpline(UvCurveRecord source, int maximumControls) =>
        Array.ConvertAll(UvCurveConverter.ToKernel(source).SplitByControlBudget(maximumControls), UvCurveConverter.ToRecord);
}
