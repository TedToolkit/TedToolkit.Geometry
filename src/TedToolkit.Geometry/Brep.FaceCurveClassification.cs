// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the UV boundary and interval classification path in query/face/p2.rs.
// Adapts full-face membership and the sampled tangent rule in topology/face/curve_on.rs and surface/surface/p6.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents a classified station in a curve's original chart.</summary>
/// <param name="Parameter">The station's curve parameter.</param>
/// <param name="Side">The side used to evaluate the curve at a knot.</param>
/// <param name="SurfaceParameters">The unclamped parameters on the face's support.</param>
/// <param name="Classification">The station's location and its boundary entity, where applicable.</param>
public readonly record struct BrepFaceCurveStation(double Parameter, SplineKnotSide Side, Point2d SurfaceParameters,
    BrepFaceUvClassification Classification);

/// <summary>Represents a classified curve interval with its endpoint and midpoint stations.</summary>
/// <param name="Start">The station at the interval minimum, evaluated from inside the interval.</param>
/// <param name="Midpoint">The midpoint station, which classifies the interval interior.</param>
/// <param name="End">The station at the interval maximum, evaluated from inside the interval.</param>
public readonly record struct BrepFaceCurveInterval(BrepFaceCurveStation Start, BrepFaceCurveStation Midpoint,
    BrepFaceCurveStation End)
{
    /// <summary>Gets the interval in the original curve parameterization.</summary>
    public ParameterInterval Parameters => new(Start.Parameter, End.Parameter);
}

/// <summary>Represents the subdivision and boundary contacts of a curve in a face chart.</summary>
public sealed class BrepFaceCurveClassification
{
    private readonly BrepFaceCurveInterval[] _intervals;
    private readonly BrepFaceCurveStation[] _isolatedContacts;

    internal BrepFaceCurveClassification(BrepFaceCurveInterval[] intervals, BrepFaceCurveStation[] isolatedContacts)
    {
        _intervals = intervals;
        _isolatedContacts = isolatedContacts;
    }

    /// <summary>Gets the intervals in parameter order, including intervals outside the face.</summary>
    public ReadOnlySpan<BrepFaceCurveInterval> Intervals => _intervals;

    /// <summary>Gets contacts with no retained interval on their side of the curve parameter.</summary>
    public ReadOnlySpan<BrepFaceCurveStation> IsolatedContacts => _isolatedContacts;
}

public sealed partial class Brep
{
    /// <summary>Classifies a UV curve against the support rectangle and trims of one face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="trace">The curve on the face's current spline surface.</param>
    /// <param name="vertexTolerance">The finite nonnegative model-space distance for matching a boundary vertex.</param>
    /// <param name="cancellationToken">Cancels the boundary intersection search and interval classification.</param>
    /// <returns>The inside, outside, and boundary intervals and any isolated boundary contacts.</returns>
    /// <remarks>Intervals are split at trim contacts, the trace chart limits, and positional breaks.
    /// Different sides of a break retain their own UV coordinates and classifications. On successful face
    /// classification, the Rust face query represents exterior stations as Unknown. This method reports
    /// those stations as <see cref="BrepFacePointLocation.Outside"/>.</remarks>
    /// <exception cref="ArgumentNullException">The trace is null.</exception>
    /// <exception cref="ArgumentException">The trace uses a different supporting surface.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A trim or contact cannot be resolved at the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepFaceCurveClassification ClassifyFaceCurve(BrepFaceId face, CurveOnSurface trace,
        double vertexTolerance = DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(trace);
        ValidateCurveClassificationTolerance(vertexTolerance, nameof(vertexTolerance));
        var entity = RequireFaceForQuery(face);
        if (!ReferenceEquals(entity.Surface, trace.Surface))
            throw new ArgumentException("The trace must use the face's current surface.", nameof(trace));
        cancellationToken.ThrowIfCancellationRequested();
        return ClassifyFaceTrace(entity, trace, vertexTolerance, cancellationToken);
    }

    /// <summary>Classifies a spatial curve with a known face chart or a verified full-interval projection.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="curve">The spatial curve to classify.</param>
    /// <param name="interval">A finite interval of positive width in the curve's original chart.</param>
    /// <param name="classification">The interval and boundary classifications on success, or null.</param>
    /// <param name="tolerance">The finite nonnegative model-space distance for projection, edge runs and vertex matching.</param>
    /// <param name="cancellationToken">Cancels projection and classification.</param>
    /// <returns>True when the full interval can be classified using the face chart.</returns>
    /// <remarks>The classification retains the original curve parameterization, including intervals outside the face trims.
    /// On affine faces, the UV projection can also extend outside the support rectangle. Fitting a trace on a curved support
    /// requires a positive tolerance. When several projections qualify, the result uses the first in UV order.
    /// On a planar face, two crossings of one straight edge by a spatial circular spline can describe a
    /// single contact within the model's contact tolerance. Its station retains the source curve's unclamped UV.
    /// An arc interval at a contact can lie on the edge when its entire extent is certified within the
    /// supplied tolerance plus the stored edge tolerance. A supplied UV trace keeps its own trim crossings.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, interval, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryClassifyFaceCurve(BrepFaceId face, ICurve3d curve, ParameterInterval interval,
        [NotNullWhen(true)] out BrepFaceCurveClassification? classification, double tolerance = DefaultTolerance,
        CancellationToken cancellationToken = default) =>
        TryClassifyFaceCurve(face, curve, interval, out classification, tolerance, testMembership: false, cancellationToken);

    // SolidCore's rotational axis guard requires an interior interval, so isolated contacts and coincident edges do not count.
    internal bool FaceHasInteriorAlongSegment(BrepFaceId face, LineSegment3d segment, double tolerance)
    {
        if (!TryClassifyFaceCurve(face, segment, new(0, 1), out var classification, tolerance))
            return false;
        foreach (var part in classification.Intervals)
            if (part.Midpoint.Classification.Location == BrepFacePointLocation.Interior)
                return true;
        return false;
    }

    /// <summary>Determines whether the entire curve interval lies within a face or along its boundary edges.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="curve">The spatial curve to test.</param>
    /// <param name="interval">The interval to test in the original curve parameterization.</param>
    /// <param name="tolerance">The finite positive model-space distance for surface coincidence and vertex matching.</param>
    /// <param name="cancellationToken">Cancels projection and classification.</param>
    /// <returns>Whether the curve has a verified trace on the face and every interval lies in its interior or on an edge.</returns>
    /// <remarks>An explicit <see cref="CurveOnSurface"/> on the current support supplies a trace directly. Other curves are
    /// projected onto the support and checked for distance and tangency. A fitted projection must span the full interval.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, interval, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool IsCurveOnFace(BrepFaceId face, ICurve3d curve, ParameterInterval interval, double tolerance = DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return TryClassifyFaceCurve(face, curve, interval, out _, tolerance, testMembership: true, cancellationToken);
    }

    private bool TryClassifyFaceCurve(BrepFaceId face, ICurve3d curve, ParameterInterval interval,
        [NotNullWhen(true)] out BrepFaceCurveClassification? classification, double tolerance, bool testMembership,
        CancellationToken cancellationToken, bool splitAtChartBounds = true)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ValidateCurveClassificationTolerance(tolerance, nameof(tolerance));
        if (!(curve.DomainStart <= interval.Min && interval.Max <= curve.DomainEnd && interval.Length > 0 &&
            double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var entity = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        classification = null;
        try
        {
            foreach (var trace in ReadFaceTraces(entity, curve, interval, tolerance, testMembership, cancellationToken))
            {
                var candidate = ClassifyFaceTrace(entity, trace, tolerance, cancellationToken, splitAtChartBounds: splitAtChartBounds,
                    spatialSource: !testMembership && splitAtChartBounds ? curve as BSplineCurve : null);
                if (testMembership && !HasOnlyRetainedIntervals(candidate))
                    continue;
                classification = candidate;
                return true;
            }
            return false;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static IEnumerable<CurveOnSurface> ReadFaceTraces(BrepFace face, ICurve3d curve, ParameterInterval interval,
        double tolerance, bool requireTangency, CancellationToken cancellationToken)
    {
        if (curve is CurveOnSurface authored && ReferenceEquals(face.Surface, authored.Surface))
        {
            yield return interval.HasSameBounds(authored.DomainStart, authored.DomainEnd) ? authored : authored.Extract(interval);
            yield break;
        }

        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
        if (plane is not null)
        {
            if (ReadAffineFaceTrace(face.Surface, plane, curve, interval, tolerance, requireTangency, cancellationToken) is { } projected)
                yield return projected;
            yield break;
        }

        foreach (var trace in ReadCoincidentProjections(face.Surface, curve, interval, tolerance, requireTangency, cancellationToken))
            yield return trace;
    }

    private static CurveOnSurface? ReadAffineFaceTrace(BSplineSurface surface, PlanarSurface3d plane, ICurve3d curve,
        ParameterInterval interval, double tolerance, bool requireTangency, CancellationToken cancellationToken)
    {
        if (!CertifiedCurveSegments.TryReadProfile(curve, interval, out var nets))
            return null;
        var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
        var length = normal.Length();
        if (!(length.Low > 0 && double.IsFinite(length.High)))
            return null;
        var origin = new RoundedVector3d(plane.Origin);
        foreach (var net in nets)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var control in net)
            {
                var height = (control.Project() - origin).Dot(normal) / length;
                if (!(height.Magnitude <= tolerance))
                    return null;
            }
        }
        if (requireTangency)
        {
            // SolidCore samples 2 * (degree + 5) stations on the interval plus its midpoint.
            var planeNormal = plane.AxisU.Cross(plane.AxisV);
            if (!planeNormal.TryNormalizeDirection(out var unitNormal))
                return null;
            var count = 2 * (nets.Max(net => net.Length) + 4);
            for (var i = 0; i <= count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var tangent = curve.EvaluateJet(interval.Evaluate((double)i / count),
                    i == count ? SplineKnotSide.Left : SplineKnotSide.Right).FirstDerivative;
                if (!IsCoincidentTangent(tangent, unitNormal))
                    return null;
            }
        }

        if (SurfaceParameterCurves.OnPlane(plane, curve, interval) is not ICurve3d uv)
            return null;
        var spline = BrepCurveGeometry.ToBoundedSpline(uv, interval, tolerance);
        return new(surface, spline);
    }

    private static bool HasOnlyRetainedIntervals(BrepFaceCurveClassification classification)
    {
        if (classification.Intervals.IsEmpty)
            return false;
        foreach (var part in classification.Intervals)
            if (!IsRetainedFaceInterval(part))
                return false;
        return true;
    }

    private static bool IsRetainedFaceInterval(BrepFaceCurveInterval part) =>
        part.Midpoint.Classification.Location is BrepFacePointLocation.Interior or BrepFacePointLocation.Edge;

    private BrepFaceCurveClassification ClassifyFaceTrace(BrepFace face, CurveOnSurface trace, double vertexTolerance,
        CancellationToken cancellationToken, FaceUvRegion? region = null, bool splitAtChartBounds = true,
        BSplineCurve? spatialSource = null)
    {
        region ??= new FaceUvRegion(this, face);
        var curve = trace.ParameterCurve;
        var chart = trace.SurfaceDomain;
        // A rollover uses trim contacts. Extending the chart sides to infinite lines would split a rail
        // that circles the face without touching it. A restricted trace chart still limits its membership.
        var chartCuts = splitAtChartBounds || chart != face.Surface.ActiveSurfaceBounds ? chart : (Bounds2d?)null;
        var cuts = region.FindCurveCuts(curve, out _, cancellationToken, chartCuts,
            preferTrimContacts: chartCuts == face.Surface.ActiveSurfaceBounds);
        var intervals = new BrepFaceCurveInterval[cuts.Length - 1];
        for (var i = 0; i < intervals.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var start = ReadStation(cuts[i], SplineKnotSide.Right, endpoint: true);
            var end = ReadStation(cuts[i + 1], SplineKnotSide.Left, endpoint: true);
            var middle = ReadStation(double.Lerp(start.Parameter, end.Parameter, .5), SplineKnotSide.Right, endpoint: false);
            intervals[i] = new(start, middle, end);
        }

        if (spatialSource is not null && face.Plane is { } plane && chart == face.Surface.ActiveSurfaceBounds &&
            ReadSpatialArcContact(plane, spatialSource, intervals, vertexTolerance, cancellationToken) is { } touch)
        {
            if (touch.MergedParameter is { } t)
            {
                var start = intervals[0].Start;
                var end = intervals[^1].End;
                var left = ReadStation(double.Lerp(start.Parameter, t, .5), SplineKnotSide.Right, endpoint: false);
                var right = ReadStation(double.Lerp(t, end.Parameter, .5), SplineKnotSide.Right, endpoint: false);
                if (left.Classification.Location != BrepFacePointLocation.Interior ||
                    right.Classification.Location != BrepFacePointLocation.Interior)
                    return new(intervals, []);
                var station = new BrepFaceCurveStation(t, SplineKnotSide.Left, trace.EvaluateUv(t),
                    new(BrepFacePointLocation.Edge, touch.Edge));
                intervals = [new(start, left, station), new(station with { Side = SplineKnotSide.Right }, right, end)];
            }
            ClassifySpatialArcRuns(spatialSource, intervals, touch.Edge, vertexTolerance, cancellationToken);
            // Both outer intervals meet the interior or the contacted edge. Neither cut can be isolated.
            return new(intervals, []);
        }

        var isolated = new List<BrepFaceCurveStation>();
        for (var i = 0; i < cuts.Length; i++)
        {
            var hasLeft = i > 0;
            var hasRight = i < intervals.Length;
            var leftRetained = hasLeft && intervals[i - 1].Midpoint.Classification.Location != BrepFacePointLocation.Outside;
            var rightRetained = hasRight && intervals[i].Midpoint.Classification.Location != BrepFacePointLocation.Outside;
            if (hasLeft && hasRight && curve.HasPointQueryBreak(cuts[i]))
            {
                if (!leftRetained)
                    AppendContact(intervals[i - 1].End);
                if (!rightRetained)
                    AppendContact(intervals[i].Start);
            }
            else if (!leftRetained && !rightRetained)
            {
                AppendContact(hasRight ? intervals[i].Start : intervals[i - 1].End);
            }
        }
        return new(intervals, isolated.ToArray());

        BrepFaceCurveStation ReadStation(double parameter, SplineKnotSide side, bool endpoint)
        {
            var uv = trace.EvaluateUv(parameter, side);
            BrepFaceUvClassification location = default;
            if (chart.Contains(uv, endpoint ? region.Resolution : 0))
            {
                var membership = region.Classify(uv, out var boundary);
                if (boundary is { } trim)
                    location = ReadTrimClassification(trim, parameter, side, endpoint);
                else if (membership == FaceUvRegion.UvLocation.Inside)
                    location = new(BrepFacePointLocation.Interior);
            }
            return new(parameter, side, uv, location);
        }

        BrepFaceUvClassification ReadTrimClassification(BrepTrim trim, double parameter, SplineKnotSide side, bool endpoint)
        {
            if (trim.SingularVertex is { } singular)
                return new(BrepFacePointLocation.Vertex, vertex: singular);
            if (trim.Edge is not { } edge)
                return default;
            if (endpoint)
            {
                var entity = GetEdge(edge);
                var point = trace.Evaluate(parameter, side);
                if (entity.StartVertex is { } start && GetVertex(start).Point.OffsetFrom(point).Length <= vertexTolerance)
                    return new(BrepFacePointLocation.Vertex, vertex: start);
                if (entity.EndVertex is { } end && GetVertex(end).Point.OffsetFrom(point).Length <= vertexTolerance)
                    return new(BrepFacePointLocation.Vertex, vertex: end);
            }
            return new(BrepFacePointLocation.Edge, edge: edge);
        }

        void AppendContact(BrepFaceCurveStation station)
        {
            if (station.Classification.Location != BrepFacePointLocation.Outside)
                isolated.Add(station);
        }
    }

    private static void ValidateCurveClassificationTolerance(double tolerance, string name)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(name);
    }
}
