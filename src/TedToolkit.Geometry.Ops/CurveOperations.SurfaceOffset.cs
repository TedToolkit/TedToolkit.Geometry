// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset_on_surface in SolidCore's solidcore-ops/src/curve.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Offsets a recorded curve by a constant geodesic distance along a one-face sheet's surface.</summary>
    /// <param name="curve">A portable curve with a finite increasing domain.</param>
    /// <param name="sheet">A one-face body defining the support surface and its UV box.</param>
    /// <param name="distance">The positive arc length in model units, at most one billion.</param>
    /// <param name="side">The side relative to traversal and the natural U-cross-V surface normal.</param>
    /// <param name="tolerance">The finite positive target for the fit deviation in model units.</param>
    /// <param name="cancellationToken">Cancels shooting and refinement.</param>
    /// <returns>A portable cubic spline in the original guide parameters and its measured midpoint error.</returns>
    /// <remarks>The offset uses the surface parameter rectangle. Face trimming loops do not clip the result.</remarks>
    /// <exception cref="ArgumentException">The curve or sheet is invalid, or the distance, side, or tolerance is invalid.</exception>
    /// <exception cref="GeodesicOffsetException">The offset could not be constructed or the fit exceeded the requested tolerance.</exception>
    public static (SplineCurveRecord Curve, double MaximumMidpointError) OffsetOnSurface(CurveRecord curve, BrepRecord sheet,
        double distance, CurveOffsetSide side, double tolerance, CancellationToken cancellationToken = default)
    {
        if (!(distance > 0 && distance <= MaximumFitCoordinate))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (curve is SurfaceIntersectionCurveRecord)
            throw new ArgumentException("A surface-intersection trace is not a supported offset guide.", nameof(curve));

        var guide = CurveConverter.ToKernel(curve);
        var body = BrepConverter.ToKernel(sheet, validateTopology: true);
        if (body.Faces.Length != 1)
            throw new ArgumentException("The sheet must contain one surface face.", nameof(sheet));
        var face = body.Faces[0];
        var surface = (ISurface3d?)face.Plane ?? face.NurbsForm;
        var u = face.Surface.DomainU;
        var v = face.Surface.DomainV;
        var bounds = face.ModeledDomain ?? new Bounds2d(u.Start, v.Start, u.End, v.End);
        var result = SurfaceGeodesicOffset.Create(surface, bounds, guide, new(guide.DomainStart, guide.DomainEnd),
            distance, side, tolerance, cancellationToken);
        if (result.MaximumMidpointError > tolerance)
            throw new GeodesicOffsetException(GeodesicOffsetFailure.FitPastTolerance,
                "The fitted offset exceeded the midpoint tolerance at the station limit.");
        return ((SplineCurveRecord)CurveConverter.ToRecord(result.Curve), result.MaximumMidpointError);
    }
}
