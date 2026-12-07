// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts UV curve trimming in topology/face/p2.rs and face silhouettes in intersect/topology_solver/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Retains the portions of a curve on a face that lie in its UV region or on its boundary.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="trace">A UV curve lifted on the face's current spline surface.</param>
    /// <param name="cancellationToken">Cancels the trim search.</param>
    /// <returns>The retained positive-length portions in source parameter order.</returns>
    /// <remarks>Each portion retains the original curve parameterization. A constant UV curve
    /// or an isolated contact contributes no portion.</remarks>
    /// <exception cref="ArgumentNullException">The trace is null.</exception>
    /// <exception cref="ArgumentException">The trace uses a different surface.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">The trim intersections cannot be resolved at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public CurveOnSurface[] TrimCurveOnFace(BrepFaceId face, CurveOnSurface trace, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(trace);
        var entity = RequireFaceForQuery(face);
        if (!ReferenceEquals(trace.Surface, entity.Surface))
            throw new ArgumentException("The trace must use the face's current surface.", nameof(trace));
        var controls = trace.ParameterCurve.ControlPoints;
        var hasSpan = false;
        foreach (var control in controls[1..])
            hasSpan |= control != controls[0];
        if (!hasSpan)
            return [];
        var region = new FaceUvRegion(this, entity);
        var retained = region.ClipParameterIntervals(trace.ParameterCurve, cancellationToken);
        return retained.Select(range => range.Min == trace.DomainStart && range.Max == trace.DomainEnd ? trace : trace.Extract(range)).ToArray();
    }

    /// <summary>Finds regular view silhouettes on a spline face and trims them to its UV loops.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="projection">The parallel view direction or perspective eye.</param>
    /// <param name="distanceTolerance">The positive model-space deviation allowed at sampled trace locations.</param>
    /// <param name="angleToleranceRadians">The positive allowed tangent turn, at most π/2.</param>
    /// <param name="segments">The clipped spatial and UV spline pairs on success.</param>
    /// <param name="cancellationToken">Cancels discovery or clipping.</param>
    /// <returns>True when the bounded branch search and the trim intersections could be evaluated.</returns>
    /// <remarks>Each retained pair uses the same cut interval. Branch discovery uses the finite
    /// regular-spline search of <see cref="BSplineSurface.TryFindSilhouetteBranches"/>.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or a tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool TryGetFaceSilhouetteCurves(BrepFaceId face, PlaneProjection3d projection, double distanceTolerance,
        double angleToleranceRadians, out SurfaceSilhouetteSegment[] segments, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        segments = [];
        var entity = RequireFaceForQuery(face);
        if (entity.ProceduralBlend is not null)
            return false;
        try
        {
            var region = new FaceUvRegion(this, entity);
            if (!entity.Surface.TryFindSilhouetteBranches(projection, distanceTolerance, angleToleranceRadians,
                    out var branches, region.Domain, cancellationToken))
                return false;
            var retained = new List<SurfaceSilhouetteSegment>();
            foreach (var branch in branches)
            {
                var uv = (BSplineCurve2d)branch.Parameters;
                var parameterCurve = uv.EmbeddedCurve.ToFiniteCartesianSpline();
                foreach (var range in region.ClipParameterIntervals(parameterCurve, cancellationToken))
                {
                    if (range.Min == uv.DomainStart && range.Max == uv.DomainEnd)
                    {
                        retained.Add(branch);
                        continue;
                    }
                    var spatial = ((BSplineCurve)branch.Curve).Extract(range);
                    var cut = parameterCurve.Extract(range);
                    var uvControls = cut.ControlPoints.ToArray().Select(static p => new Point2d(p.X, p.Y)).ToArray();
                    retained.Add(new(spatial, new BSplineCurve2d(cut.Degree, uvControls, cut.Knots)));
                }
            }
            segments = retained.ToArray();
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
