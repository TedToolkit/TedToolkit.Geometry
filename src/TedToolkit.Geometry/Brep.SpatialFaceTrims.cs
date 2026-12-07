// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spatial-curve branch of topology/face/p2.rs::curves_by_trimming.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Finds the portions of a spatial curve that lie within a face or along its edges.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="curve">The spatial curve to trim.</param>
    /// <param name="curveDomain">The finite range to trim, or null for the curve's finite natural interval.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance. The body tolerance is used when larger.</param>
    /// <param name="cancellationToken">Cancels projection and trimming.</param>
    /// <returns>The retained positive-length intervals in the original curve parameterization, ordered by start.</returns>
    /// <remarks>Isolated contacts and constant portions contribute no interval. When a full trace cannot be recovered,
    /// the search clips supported spline, polyline, or line overlaps against the face trims. The returned ranges can be
    /// used directly with the source curve.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, range, or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve has no supported representation for the overlap search.</exception>
    /// <exception cref="ArithmeticException">The contact or trim cannot be resolved at the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public ParameterInterval[] GetFaceCurveTrimIntervals(BrepFaceId face, ICurve3d curve,
        ParameterInterval? curveDomain = null, double tolerance = DefaultTolerance, CancellationToken cancellationToken = default)
    {
        var range = BSplineSurface.ResolveIntersectionCurveDomain(curve, tolerance, curveDomain);
        var entity = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        if (range.Length == 0 || IsConstantSpatialPortion(curve, range))
            return [];

        var reach = Math.Max(Tolerance, tolerance);
        var region = new FaceUvRegion(this, entity);
        CurveOnSurface[] traces;
        try
        {
            traces = ReadFaceTraces(entity, curve, range, reach, requireTangency: false, cancellationToken).ToArray();
        }
        catch (ArithmeticException)
        {
            // A full projection can fail at an exit from the support while another span still lies on it.
            traces = [];
        }

        var retained = new List<ParameterInterval>();
        if (traces.Length > 0)
        {
            foreach (var trace in traces)
                foreach (var part in ClassifyFaceTrace(entity, trace, reach, cancellationToken, region).Intervals)
                    if (IsRetainedFaceInterval(part))
                        retained.Add(part.Parameters);
        }
        else
        {
            var overlaps = entity.Surface.FindCurveContacts(curve, reach, range, region.Domain, includePoints: false, cancellationToken);
            foreach (var overlap in overlaps.Overlaps)
                retained.AddRange(region.ClipParameterIntervals(overlap.Trace.ParameterCurve, cancellationToken));
        }

        var ordered = new List<ParameterInterval>();
        foreach (var segment in retained.OrderBy(part => part.Min).ThenBy(part => part.Max))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (IsConstantSpatialPortion(curve, segment))
                continue;
            if (ordered.Count == 0 || ordered[^1].Max < segment.Min ||
                ordered[^1].Max == segment.Min && HasPositionBreak(segment.Min))
                ordered.Add(segment);
            else
                ordered[^1] = new(ordered[^1].Min, Math.Max(ordered[^1].Max, segment.Max));
        }
        return ordered.ToArray();

        bool HasPositionBreak(double parameter) => curve is BSplineCurve spline ? spline.HasPointQueryBreak(parameter) :
            curve.Evaluate(parameter, SplineKnotSide.Left) != curve.Evaluate(parameter, SplineKnotSide.Right);
    }

    private static bool IsConstantSpatialPortion(ICurve3d curve, ParameterInterval range)
    {
        if (curve is CurveOnSurface trace)
        {
            var controls = trace.ParameterCurve.Extract(range).ControlPoints;
            foreach (var control in controls[1..])
                if (control != controls[0])
                    return false;
            return true;
        }
        if (!CertifiedCurveSegments.TryRead(curve, range, reversed: false, subdivisionDepth: 0, out var nets))
            return false;
        var origin = nets[0][0].Project();
        foreach (var net in nets)
            foreach (var control in net)
                if (!((control.Project() - origin).Length().High <= 1e-12))
                    return false;
        return true;
    }
}
