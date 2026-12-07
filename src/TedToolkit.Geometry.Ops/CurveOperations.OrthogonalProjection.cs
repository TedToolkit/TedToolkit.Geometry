// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable curve and edge projections in solidcore-ops/src/spline_projection.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable planar image of a bounded spatial curve.</summary>
/// <param name="Image">The projected spline in target coordinates and its optional linear extent.</param>
/// <param name="SourceInterval">The source parameter interval.</param>
/// <param name="IsReversed">Whether the planar image traverses the source interval in reverse.</param>
/// <param name="KeepsSourceParameters">Whether the spline parameter is the source parameter, reflected when reversed.</param>
/// <param name="FullEllipse">The analytic ellipse image of a complete, full-rank conic.</param>
public sealed record ProjectedBoundedCurve(ProjectedPlanarSpline Image, ParameterInterval SourceInterval, bool IsReversed,
    bool KeepsSourceParameters, PlanarEllipseImage? FullEllipse)
{
    /// <summary>Gets the spatial arc proved on the selected spline interval, in the requested traversal direction.</summary>
    public CircularArc3d? CertifiedSourceArc { get; init; }

    internal static ProjectedBoundedCurve FromKernel(BoundedCurveProjection projection) =>
        new(new(UvCurveConverter.ToRecord(projection.Image.Spline), projection.Image.LinearExtent), projection.SourceInterval,
            projection.IsReversed, projection.KeepsSourceParameters, projection.FullEllipse)
        { CertifiedSourceArc = projection.CertifiedSourceArc };
}

public static partial class CurveOperations
{
    /// <summary>Projects a selected interval of a portable spatial curve onto a plane.</summary>
    /// <param name="source">The spatial curve record.</param>
    /// <param name="interval">The finite source interval of positive width.</param>
    /// <param name="target">The orthonormal target frame.</param>
    /// <param name="result">The exact portable image or null when unavailable.</param>
    /// <param name="options">The traversal direction and optional parallel requirement.</param>
    /// <param name="expectedEndpoints">Optional world endpoints to verify within tolerance, in traversal order.</param>
    /// <returns>True when an exact planar image is available.</returns>
    /// <exception cref="ArgumentException">The record, target frame or expected endpoints are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    public static bool TryProjectCurveOntoPlane(CurveRecord source, ParameterInterval interval, Frame3d target,
        [NotNullWhen(true)] out ProjectedBoundedCurve? result, BoundedCurveProjectionOptions options = default,
        (Point3d Start, Point3d End)? expectedEndpoints = null) =>
        TryProjectCurveOntoPlane(source, null, interval, target, out result, options, expectedEndpoints);

    /// <summary>Projects a selected interval and verifies an optional portable conic label against the spline.</summary>
    /// <param name="source">The spatial curve record in its original parameterization.</param>
    /// <param name="conicLabel">The optional circle or ellipse definition of a complete spline form.</param>
    /// <param name="interval">The finite source interval of positive width.</param>
    /// <param name="target">The orthonormal target frame.</param>
    /// <param name="result">The exact portable image or null when unavailable.</param>
    /// <param name="options">The traversal direction and optional parallel requirement.</param>
    /// <param name="expectedEndpoints">Optional world endpoints to verify within tolerance, in traversal order.</param>
    /// <returns>True when an exact planar image is available. An unproved label supplies no classification.</returns>
    public static bool TryProjectCurveOntoPlane(CurveRecord source, CurveRecord? conicLabel, ParameterInterval interval, Frame3d target,
        [NotNullWhen(true)] out ProjectedBoundedCurve? result, BoundedCurveProjectionOptions options = default,
        (Point3d Start, Point3d End)? expectedEndpoints = null)
    {
        var label = ReadOptionalConicLabel(conicLabel);
        if (!CurveConverter.ToKernel(source).TryProjectOntoPlane(label, interval, target, out var image, options, expectedEndpoints))
        {
            result = null;
            return false;
        }
        result = ProjectedBoundedCurve.FromKernel(image);
        return true;
    }

    private static ICurve3d? ReadOptionalConicLabel(CurveRecord? record)
    {
        if (record is not (CircleRecord or EllipseRecord))
            return null;
        try
        {
            return CurveConverter.ToKernel(record);
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException)
        {
            return null;
        }
    }
}

public static partial class BrepOperations
{
    /// <summary>Projects portable edges from their curve and endpoint records without building the body.</summary>
    /// <param name="body">The portable body containing the selected edge and vertex records.</param>
    /// <param name="edges">The selected edge IDs in requested result order.</param>
    /// <param name="target">The orthonormal target frame.</param>
    /// <param name="requireParallel">Whether the selected edge must lie in a plane parallel to the target.</param>
    /// <param name="tolerance">The positive finite model tolerance, or null to use the body's tolerance.</param>
    /// <returns>One slot per selection. An invalid ID, missing endpoint, or unreadable edge leaves a null slot.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">The target frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public static ProjectedBoundedCurve?[] ProjectEdgesOntoPlane(BrepRecord body, ReadOnlySpan<BrepEdgeId> edges, Frame3d target,
        bool requireParallel = false, double? tolerance = null)
    {
        ArgumentNullException.ThrowIfNull(body);
        var distance = tolerance ?? body.Tolerance ?? Brep.DefaultTolerance;
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var origin = target.Origin;
        if (!target.IsValid() || !(double.IsFinite(origin.X) && double.IsFinite(origin.Y) && double.IsFinite(origin.Z)))
            throw new ArgumentException("A finite orthonormal target frame is required.", nameof(target));

        var results = new ProjectedBoundedCurve?[edges.Length];
        var options = new BoundedCurveProjectionOptions(RequireParallel: requireParallel, Tolerance: distance);
        for (var i = 0; i < edges.Length; i++)
        {
            var index = edges[i].Index;
            if (body.Edges.IsDefault || (uint)index >= (uint)body.Edges.Length || body.Vertices.IsDefault ||
                body.Edges[index] is not { } edge || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                (uint)start >= (uint)body.Vertices.Length || (uint)end >= (uint)body.Vertices.Length ||
                body.Vertices[start] is not { } first || body.Vertices[end] is not { } last || !(edge.Start < edge.End))
                continue;
            try
            {
                CurveOperations.TryProjectCurveOntoPlane(edge.Curve, edge.CurveLabel, new(edge.Start, edge.End), target, out results[i], options,
                    (ReadPoint(first.Point), ReadPoint(last.Point)));
            }
            catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
            {
                results[i] = null;
            }
        }
        return results;

        static Point3d ReadPoint(Coordinate3 point) => new(point.X, point.Y, point.Z);
    }
}
