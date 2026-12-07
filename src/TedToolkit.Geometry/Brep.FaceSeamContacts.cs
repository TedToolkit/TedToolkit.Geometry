// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts classification of isolated seam contacts in topology/face/p4.rs and intersect/curve_class/p7.rs.

namespace TedToolkit.Geometry;

/// <summary>An isolated contact between a natural surface seam and the interior of a face edge.</summary>
/// <param name="Edge">The spatial edge in the source body.</param>
/// <param name="EdgeParameter">The parameter in the edge's original chart.</param>
/// <param name="SurfaceParameters">The seam point in the face's natural chart, on its minimum side.</param>
/// <param name="Point">The model-space point evaluated on the seam.</param>
public readonly record struct BrepFaceSeamContact(BrepEdgeId Edge, double EdgeParameter, Point2d SurfaceParameters, Point3d Point);

public sealed partial class Brep
{
    /// <summary>Finds isolated natural seam contacts using the face's model-space edges.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="axis">The periodic coordinate held constant on the seam.</param>
    /// <param name="contacts">Interior edge contacts in seam order, or an empty array.</param>
    /// <param name="cancellationToken">Cancels the search between edges.</param>
    /// <returns>True when the search resolved all edge contacts. Otherwise false.</returns>
    /// <remarks>Searches both outer and inner edge loops. Endpoint and coincident span contacts are excluded.
    /// A nonperiodic axis has an empty result. Supports splines with positive weights, lines, polylines, and circular or elliptical curves.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or axis is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryGetFaceSeamContacts(BrepFaceId face, SurfaceParameterAxis axis, out BrepFaceSeamContact[] contacts,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var surface = RequireFaceForQuery(face).Surface;
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        contacts = [];
        try
        {
            if (!surface.IsPeriodic(axis) || !surface.IsClosed(axis, distanceTolerance: Tolerance))
                return true;
            var fixedU = axis == SurfaceParameterAxis.U;
            var fixedValue = fixedU ? surface.DomainU.Start : surface.DomainV.Start;
            var seam = fixedU ? surface.CreateIsoCurveAtU(fixedValue) : surface.CreateIsoCurveAtV(fixedValue);
            var result = new List<BrepFaceSeamContact>();
            foreach (var id in GetFaceEdgeIds(face).Distinct())
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = GetEdge(id);
                if (edge.Interval.Length == 0)
                    continue;
                if (!TryReadSeamEdgeContacts(id, edge, seam, fixedU, fixedValue, result))
                    return false;
            }
            contacts = result.OrderBy(hit => fixedU ? hit.SurfaceParameters.Y : hit.SurfaceParameters.X)
                .ThenBy(hit => hit.Edge.Index).ThenBy(hit => hit.EdgeParameter).ToArray();
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadSeamEdgeContacts(BrepEdgeId id, BrepEdge edge, BSplineCurve seam, bool fixedU, double fixedValue,
        List<BrepFaceSeamContact> result, List<FaceSeamRun>? runs = null)
    {
        var interval = edge.Interval;
        var curve = edge.Curve;
        var guide = curve switch
        {
            BSplineCurve spline => spline.Extract(interval),
            HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var cartesian) => cartesian.Extract(interval),
            Line3d or LineSegment3d or Polyline3d or Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d =>
                BrepCurveGeometry.ToBoundedSpline(edge, 0),
            _ => null
        };
        if (guide is null)
            return false;

        var tolerance = Math.Max(Tolerance, edge.Tolerance);
        var parameterSlack = 64 * (double.BitIncrement(1d) - 1) * Math.Max(interval.Length, interval.MaximumMagnitude);
        var intersections = seam.IntersectCurve(guide, tolerance);
        if (runs is not null)
        {
            foreach (var span in intersections.LinearOverlaps.Concat(intersections.CurvedOverlaps))
            {
                var from = seam.Evaluate(span.FirstParameters.Midpoint);
                var to = guide.Evaluate(double.Lerp(span.SecondStartParameter, span.SecondEndParameter, .5));
                runs.Add(new(id, from.OffsetFrom(to).Length));
            }
        }
        foreach (var hit in intersections.Points)
        {
            double parameter;
            if (curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d)
            {
                var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, tolerance, SingleResult: true);
                var spatial = BrepCurveGeometry.SolvePoint(edge, hit.SecondPoint, options);
                if (spatial.Length == 0)
                    return false;
                parameter = spatial[0].Parameters.Min;
            }
            else
            {
                parameter = curve is Line3d or LineSegment3d
                    ? interval.Evaluate(hit.SecondParameter)
                    : hit.SecondParameter;
            }
            if (!(parameter - interval.Min > parameterSlack && interval.Max - parameter > parameterSlack) ||
                result.Any(previous => previous.Edge == id && Math.Abs(previous.EdgeParameter - parameter) <= parameterSlack &&
                    previous.Point.OffsetFrom(hit.FirstPoint).Length <= tolerance))
                continue;

            var uv = fixedU ? new Point2d(fixedValue, hit.FirstParameter) : new Point2d(hit.FirstParameter, fixedValue);
            result.Add(new(id, parameter, uv, hit.FirstPoint));
        }
        return true;
    }

    private readonly record struct FaceSeamRun(BrepEdgeId Edge, double MidpointGap);
}
