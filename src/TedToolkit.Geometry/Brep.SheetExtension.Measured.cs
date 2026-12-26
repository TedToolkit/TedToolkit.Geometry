// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/extend.rs::{one_face,all_along,ExtendNote::MiddleOnly}.

namespace TedToolkit.Geometry;

/// <summary>Determines where a whole curved side must reach the requested extension distance.</summary>
public enum SheetExtensionMeasure
{
    /// <summary>Offset the entire side along the surface when a single parameter step cannot prove that distance.</summary>
    AllAlong,
    /// <summary>Measure the continuation at the middle of the selected side.</summary>
    AtMiddle,
}

/// <summary>Explains why an all-along request used the side's midpoint instead.</summary>
public enum SheetExtensionFallback
{
    /// <summary>The requested distance is at or below the sheet tolerance.</summary>
    BelowTolerance,
    /// <summary>The offset calculation could not produce a usable curve.</summary>
    OffsetRefused,
    /// <summary>The trim and its adjacent edges could not be assembled on the continued support.</summary>
    TrimUnsupported,
}

/// <summary>Describes a successful fallback to a midpoint extension.</summary>
/// <param name="Reason">The step that prevented the all-along construction.</param>
/// <param name="OffsetFailure">The geodesic solver's reason when a shot or fit failed.</param>
/// <param name="UniformUpTo">A shorter distance established by the offset solver, when available.</param>
public readonly record struct SheetMiddleOnly(SheetExtensionFallback Reason, GeodesicOffsetFailure? OffsetFailure = null,
    double? UniformUpTo = null);

/// <summary>An extension and the reason the requested distance was established only at the midpoint, if any.</summary>
/// <param name="Result">The modeled extension or the original refusal of the midpoint construction.</param>
/// <param name="MiddleOnly">The offset refusal on a successful fallback, otherwise null.</param>
public readonly record struct BrepMeasuredSheetExtension(BrepSheetExtension Result, SheetMiddleOnly? MiddleOnly = null);

public sealed partial class Brep
{
    /// <summary>Extends a sheet and reports when the requested distance can be met only at the middle.</summary>
    /// <param name="edge">An outer boundary edge of the sheet.</param>
    /// <param name="distance">The finite positive distance in model units.</param>
    /// <param name="measure">The requested distance criterion for a whole side.</param>
    /// <param name="continuation">The kernel continuation. Tangent reflects the last span.
    /// Ruled continues along straight generators. The feature command uses <see cref="ExtendSheetFeature"/>.</param>
    /// <param name="cancellationToken">Cancels construction and geometric verification.</param>
    /// <returns>The extension result and any reason for falling back to the midpoint.</returns>
    /// <remarks>On one rectangular spline face, a proof of equal distances on every row allows a single step.
    /// Otherwise the all-along route tries a geodesic trim on the continued support. A geometric refusal
    /// preserves the accepted midpoint result. Planar and interior trims use their own boundary construction.
    /// The measurement choice applies only to single faces.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The measurement, continuation, edge or distance is invalid.</exception>
    /// <exception cref="ArgumentException">The edge does not belong to the requested outer boundary.</exception>
    /// <exception cref="NotSupportedException">The sheet cannot be continued with this boundary layout.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepMeasuredSheetExtension ExtendSheetMeasured(BrepEdgeId edge, double distance,
        SheetExtensionMeasure measure = SheetExtensionMeasure.AllAlong,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (measure is not (SheetExtensionMeasure.AllAlong or SheetExtensionMeasure.AtMiddle))
            throw new ArgumentOutOfRangeException(nameof(measure));

        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (continuation is < CertifiedSurfaceContinuation.Natural or > CertifiedSurfaceContinuation.Curvature)
            throw new ArgumentOutOfRangeException(nameof(continuation));
        RequireEdgeForQuery(edge);
        if (!IsSheet || _faces.Length == 0)
            throw new NotSupportedException("Sheet continuation requires an open face shell.");
        BrepMeasuredSheetExtension AtMiddle(SheetMiddleOnly? note = null)
        {
            var result = ExtendSheetAtMiddle(edge, distance, continuation, cancellationToken);
            return new(result, result.Body is null ? null : note);
        }

        if (measure == SheetExtensionMeasure.AtMiddle || _faces.Length != 1)
            return AtMiddle();
        var face = _faces[0];
        var domain = face.Surface.ActiveSurfaceBounds;
        if (IsPlanarSheetFace(face) || domain != face.NurbsForm.ActiveSurfaceBounds)
            return AtMiddle();

        if (face.Loops.Length != 1)
            return AtMiddle();
        var outer = ReadOuterSheetEdges(face);
        if (!outer.Contains(edge))
            throw new ArgumentException("The selected edge must belong to the outer loop.", nameof(edge));
        var side = ReadWholeSheetSides(face.Surface, domain, outer, edge, cancellationToken).Selected;
        if (face.SurfaceLabel is not null)
        {
            if (IsAnalyticSheetExtensionUniform(face, side, continuation))
                return AtMiddle();
        }
        else if (face.ProceduralBlend is null && face.Surface.IsExtensionDistanceUniform(side))
        {
            return AtMiddle();
        }

        if (face.ProceduralBlend is not null || face.SurfaceLabel is not null)
            return AtMiddle(new(SheetExtensionFallback.TrimUnsupported));
        if (distance <= Tolerance)
            return AtMiddle(new(SheetExtensionFallback.BelowTolerance));
        var reach = 3 * distance;
        if (!double.IsFinite(reach))
            return AtMiddle(new(SheetExtensionFallback.TrimUnsupported));
        try
        {
            // trim_extend/curved.rs::GROWTH allows two further lengths for the corner search.
            // The two straight neighbors of this rectangular trim continue on the picked side.
            var probe = face.Surface.ExtendBoundaryByCertifiedDistance(reach, side, continuation);
            if (probe.Status != CertifiedSurfaceExtensionStatus.Extended && probe.WorkableDistance is { } limit &&
                limit > 0 && limit < reach)
                probe = face.Surface.ExtendBoundaryByCertifiedDistance(limit, side, continuation);
            if (probe.Surface is { } support && probe.Status == CertifiedSurfaceExtensionStatus.Extended)
            {
                cancellationToken.ThrowIfCancellationRequested();
                return new(ExtendInteriorSheetTrim(face, edge, outer, distance, cancellationToken, support));
            }
        }
        catch (Exception refusal) when (refusal is NotSupportedException or ArithmeticException)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (refusal.InnerException is GeodesicOffsetException offset)
                return AtMiddle(new(SheetExtensionFallback.OffsetRefused, offset.Reason));
        }
        return AtMiddle(new(SheetExtensionFallback.TrimUnsupported));
    }
}
