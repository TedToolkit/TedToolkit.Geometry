// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the portable input and output of sweep_placed in solidcore-ops/src/sweep.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable spatial curve and its directed sweep interval in the curve's original parameters.</summary>
/// <param name="Curve">The source curve record.</param>
/// <param name="Start">The finite starting parameter.</param>
/// <param name="End">The finite ending parameter, strictly greater than the start.</param>
public readonly record struct SweepCurveRange(CurveRecord Curve, double Start, double End);

public static partial class BrepOperations
{
    /// <summary>Sweeps a portable section over exact directed ranges and reports the route used.</summary>
    /// <param name="profile">The section curves in authored world coordinates.</param>
    /// <param name="path">The ordered path intervals in their original parameters.</param>
    /// <param name="transport">How the profile orientation follows a curved path.</param>
    /// <param name="capEnds">Whether to require a solid and cap the ends of an open sweep.</param>
    /// <param name="upDirection">The finite direction used for upright transport.</param>
    /// <param name="modelTolerance">The positive finite tolerance for constructing and sewing faces.</param>
    /// <returns>The portable swept body, three motions, and construction route.</returns>
    public static (BrepRecord Body, SweepPathPlacements Placements, SweepRoute Route) SweepPlaced(ReadOnlySpan<CurveRecord> profile,
        ReadOnlySpan<SweepCurveRange> path, SweepTransport transport = SweepTransport.Follow, bool capEnds = true,
        Vector3d? upDirection = null, double modelTolerance = 1e-5)
    {
        var pieces = new List<ICurve3d>(path.Length);
        foreach (var range in path)
        {
            var curves = CurveOperations.CreateSweepCurves(range.Curve, range.Start, range.End);
            if (range.Curve is EllipseRecord && curves is [BSplineCurve spline])
            {
                // The portable ellipse interval is in radians. The sweep joins its native NURBS chart in degrees.
                curves[0] = spline.Reparameterize(new(double.RadiansToDegrees(spline.DomainStart), double.RadiansToDegrees(spline.DomainEnd)));
            }
            pieces.AddRange(curves);
        }
        var result = BrepPrimitives.CreatePlacedSweep(ReadSweepSection(profile), pieces.ToArray(), transport, capEnds, upDirection, modelTolerance);
        return (BrepConverter.ToRecord(result.Body), result.Placements, result.Route);
    }
}
