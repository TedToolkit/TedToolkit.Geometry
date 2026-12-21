// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/assert_valid/edge.rs and topology/edge/edge_form.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents geometric findings on a bounded spatial edge.</summary>
[Flags]
public enum BrepEdgeGeometryIssues
{
    /// <summary>The requested measurements found no issue.</summary>
    None = 0,
    /// <summary>The edge parameters extend more than 10⁻¹² beyond the curve domain.</summary>
    OutsideNaturalDomain = 1,
    /// <summary>The checked edge length is less than the edge tolerance minus 10⁻¹² model units.</summary>
    ShorterThanTolerance = 2,
    /// <summary>The edge supplies neither endpoint vertex.</summary>
    MissingVertices = 4,
    /// <summary>The start gap exceeds the sum of the edge and start vertex tolerances.</summary>
    StartVertexGap = 8,
    /// <summary>The end gap exceeds the sum of the edge and end vertex tolerances.</summary>
    EndVertexGap = 16,
    /// <summary>An edge-to-support gap exceeds the sum of the edge and face tolerances.</summary>
    FaceSupportGap = 32,
    /// <summary>A spatial curve or endpoint could not be evaluated.</summary>
    UnmeasuredCurve = 64,
    /// <summary>An incident support gap could not be evaluated.</summary>
    UnmeasuredFaceGap = 128,
    /// <summary>The stored spline has a full-multiplicity interior knot or an irregular one-sided tangent there.</summary>
    IrregularSplineKnot = 256,
    /// <summary>The spatial spline has an interior speed minimum below the regularity threshold.</summary>
    LowSplineSpeed = 512,
    /// <summary>The spatial spline has a curvature radius below the regularity threshold.</summary>
    SmallCurvatureRadius = 1024,
    /// <summary>A spline span has coincident controls within the model-distance tolerance, or a standalone polyline wire repeats adjacent points.</summary>
    CoincidentSplineControls = 2048,
    /// <summary>The edge's curve-on-surface UV image leaves its support's natural domain by more than 10⁻¹⁰.</summary>
    CurveOnSurfaceUvOutsideNaturalDomain = 4096,
    /// <summary>The first two spline controls coincide within the effective zero and the start has no zero-speed exemption.</summary>
    StartCoincidentSplineControls = 8192,
    /// <summary>The last two spline controls coincide within the effective zero and the end has no zero-speed exemption.</summary>
    EndCoincidentSplineControls = 16384,
}

/// <summary>Represents an edge check and the measurements available for that edge.</summary>
/// <param name="Issues">The combined findings.</param>
/// <param name="ApproximateLength">The checked length in model units, when measured. Uses five chords or spans between authored bends on a standalone polyline wire.</param>
/// <param name="StartGap">The distance to the start vertex, when measured.</param>
/// <param name="EndGap">The distance to the end vertex, when measured.</param>
/// <param name="MaximumFaceGap">The largest sampled support gap and its occurrence, when requested and measured.</param>
public readonly record struct BrepEdgeGeometryCheck(BrepEdgeGeometryIssues Issues, double? ApproximateLength = null,
    double? StartGap = null, double? EndGap = null, (BrepEdgeUseReference Occurrence, SurfaceGapSample<double> Gap)? MaximumFaceGap = null)
{
    /// <summary>Gets the first interior knot finding in the spatial curve's natural interval.</summary>
    public BSplineKnotIssue? KnotIssue { get; init; }
    /// <summary>Gets the first low-speed witness in the spatial spline's natural interval.</summary>
    public BSplineLowSpeedIssue? LowSpeedIssue { get; init; }
    /// <summary>Gets the smallest curvature radius below the threshold, when found.</summary>
    public BSplineSmallRadiusIssue? SmallRadiusIssue { get; init; }
    /// <summary>Gets the first span with coincident controls, when found.</summary>
    public ParameterInterval? CoincidentControlSpan { get; init; }

    /// <summary>Gets whether the first two legs of the stored spline polygon turn back at its start.</summary>
    public bool StartTurnsBack { get; init; }
    /// <summary>Gets whether the first two legs read from the stored spline polygon's end turn back.</summary>
    public bool EndTurnsBack { get; init; }
}

public sealed partial class Brep
{
    private const double EdgeValidationZero = 1e-12;
    private const double SplineControlCoincidenceTolerance = 1e-6;

    /// <summary>Checks the bounded edge curve, its endpoint gaps and optionally its fit to the incident face supports.</summary>
    /// <param name="edge">The spatial edge in this snapshot.</param>
    /// <param name="checkFaceGaps">Requests the sampled Level 2 support-gap check.</param>
    /// <param name="cancellationToken">Cancels the curve samples and support scans.</param>
    /// <returns>The findings and available witnesses. Each endpoint uses the corresponding stored vertex tolerance.</returns>
    /// <remarks>The support-gap check visits each distinct incident face once and uses the body tolerance when a
    /// face has no authored tolerance. Wire edges have no incident face gap. An open, single-edge exterior polyline wire
    /// preserves its authored bends and checks its line pieces. A curve on a surface is also checked
    /// over the entire UV curve against its support's natural domain. An inconclusive enclosure reports an unmeasured curve.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepEdgeGeometryCheck CheckEdgeGeometry(BrepEdgeId edge, bool checkFaceGaps = false,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireEdgeForQuery(edge);
        var issues = entity.StartVertex is null && entity.EndVertex is null ? BrepEdgeGeometryIssues.MissingVertices : default;
        var curve = entity.Curve;
        var interval = entity.Interval;
        if (curve is null || interval.IsInitial || !double.IsFinite(interval.Length) || !(curve.DomainStart <= curve.DomainEnd))
            return new(issues | BrepEdgeGeometryIssues.UnmeasuredCurve);
        var wirePolyline = curve is Polyline3d polyline && IsStandalonePolylineWire(edge, entity) ? polyline : null;
        var parameterSlack = wirePolyline is null ? EdgeValidationZero : 0;
        if (interval.Min < curve.DomainStart - parameterSlack || interval.Max > curve.DomainEnd + parameterSlack)
            return new(issues | BrepEdgeGeometryIssues.OutsideNaturalDomain);
        if (wirePolyline is not null && !(interval.Min < interval.Max))
            return new(issues | BrepEdgeGeometryIssues.UnmeasuredCurve);

        var domain = new ParameterInterval(Math.Clamp(interval.Min, curve.DomainStart, curve.DomainEnd),
            Math.Clamp(interval.Max, curve.DomainStart, curve.DomainEnd));
        double? length = null;
        ParameterInterval? coincidentSpan = null;
        try
        {
            length = wirePolyline is null
                ? MeasureEdgeValidationLength(domain, curve.Evaluate, cancellationToken)
                : MeasureStandalonePolylineLength(wirePolyline, domain, out coincidentSpan, cancellationToken);
            if (length < entity.Tolerance - EdgeValidationZero)
                issues |= BrepEdgeGeometryIssues.ShorterThanTolerance;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            issues |= BrepEdgeGeometryIssues.UnmeasuredCurve;
        }
        if (coincidentSpan.HasValue)
            issues |= BrepEdgeGeometryIssues.CoincidentSplineControls;
        var start = MeasureEndpoint(entity.StartVertex, domain.Min, SplineKnotSide.Right, BrepEdgeGeometryIssues.StartVertexGap);
        var end = MeasureEndpoint(entity.EndVertex, domain.Max, SplineKnotSide.Left, BrepEdgeGeometryIssues.EndVertexGap);
        (BrepEdgeUseReference Occurrence, SurfaceGapSample<double> Gap)? maximum = null;
        if (checkFaceGaps)
        {
            var visited = new HashSet<BrepFaceId>();
            foreach (var use in GetRadialEdgeUses(edge))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!visited.Add(use.Face))
                    continue;
                try
                {
                    if (!TryGetMaximumEdgeFaceGap(use, out var gap, cancellationToken))
                    {
                        var within = entity.Tolerance + GetFaceGapTolerance(GetFace(use.Face));
                        if (!TryCertifyRuledRoundJoinGap(edge, within, cancellationToken))
                            issues |= BrepEdgeGeometryIssues.UnmeasuredFaceGap;
                        continue;
                    }
                    if (maximum is null || gap.Target.Distance > maximum.Value.Gap.Target.Distance)
                        maximum = (use, gap);
                    if (gap.Target.Distance > entity.Tolerance + GetFaceGapTolerance(GetFace(use.Face)))
                        issues |= BrepEdgeGeometryIssues.FaceSupportGap;
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
                {
                    issues |= BrepEdgeGeometryIssues.UnmeasuredFaceGap;
                }
            }
        }
        BSplineKnotIssue? knotIssue = null;
        BSplineLowSpeedIssue? lowSpeed = null;
        BSplineSmallRadiusIssue? smallRadius = null;
        var startTurnsBack = false;
        var endTurnsBack = false;
        try
        {
            if (curve is CurveOnSurface trace)
                issues |= CheckTraceNaturalUvDomain(trace, cancellationToken);
            // The vertices of a marked exterior polyline wire are authored bends.
            var spline = wirePolyline is null ? ReadKnotValidationSpline(curve) : null;
            if (curve is (BSplineCurve or HomogeneousBSplineCurve) && spline is { ControlPoints.Length: >= 5 })
            {
                var points = spline.ControlPoints;
                startTurnsBack = SplineEndTurnsBack(points[0], points[1], points[2]);
                endTurnsBack = SplineEndTurnsBack(points[^1], points[^2], points[^3]);
            }
            knotIssue = spline?.FindFirstKnotContinuityIssue(cancellationToken);
            if (knotIssue is { } knot)
                issues |= knot.Kind == BSplineKnotIssueKind.Unmeasured ? BrepEdgeGeometryIssues.UnmeasuredCurve :
                    BrepEdgeGeometryIssues.IrregularSplineKnot;
            if (spline is not null && knotIssue?.Kind != BSplineKnotIssueKind.FullMultiplicity)
            {
                var (startCoincident, endCoincident) = CheckCoincidentSplineEnds(edge, entity, spline, cancellationToken);
                if (startCoincident)
                    issues |= BrepEdgeGeometryIssues.StartCoincidentSplineControls;
                if (endCoincident)
                    issues |= BrepEdgeGeometryIssues.EndCoincidentSplineControls;
            }
            lowSpeed = FindValidationLowSpeed(spline, cancellationToken);
            if (lowSpeed.HasValue)
                issues |= BrepEdgeGeometryIssues.LowSplineSpeed;
            if (spline is not null)
            {
                coincidentSpan = spline.FindCoincidentControlSpan(SplineControlCoincidenceTolerance, cancellationToken);
                if (coincidentSpan.HasValue)
                    issues |= BrepEdgeGeometryIssues.CoincidentSplineControls;
                smallRadius = spline.FindSmallCurvatureRadius(
                    (side, limit) => ReadTangentRadiusStretch(edge, entity, spline, spline, side, limit, cancellationToken),
                    cancellationToken);
                if (smallRadius.HasValue)
                    issues |= BrepEdgeGeometryIssues.SmallCurvatureRadius;
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            issues |= BrepEdgeGeometryIssues.UnmeasuredCurve;
        }
        return new(issues, length, start, end, maximum)
        {
            KnotIssue = knotIssue, LowSpeedIssue = lowSpeed, SmallRadiusIssue = smallRadius,
            CoincidentControlSpan = coincidentSpan, StartTurnsBack = startTurnsBack, EndTurnsBack = endTurnsBack,
        };

        double? MeasureEndpoint(BrepVertexId? id, double parameter, SplineKnotSide side, BrepEdgeGeometryIssues failure)
        {
            if (id is not { } vertex)
                return null;
            if ((uint)vertex.Index >= (uint)_vertices.Length)
            {
                issues |= BrepEdgeGeometryIssues.UnmeasuredCurve;
                return null;
            }
            try
            {
                var endpoint = GetVertex(vertex);
                var distance = curve.Evaluate(parameter, side).OffsetFrom(endpoint.Point).Length;
                if (!double.IsFinite(distance))
                    throw new ArithmeticException("The endpoint gap exceeds the finite range.");
                if (distance > entity.Tolerance + endpoint.Tolerance)
                    issues |= failure;
                return distance;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
            {
                issues |= BrepEdgeGeometryIssues.UnmeasuredCurve;
                return null;
            }
        }
    }

    // SolidCore validation/pointers.rs::end_turns_back uses the spatial polygon for a 3D spline.
    private static bool SplineEndTurnsBack(Point3d end, Point3d next, Point3d third)
    {
        var first = next.OffsetFrom(end);
        var second = third.OffsetFrom(next);
        var firstLength = Math.Sqrt(first.LengthSquared);
        var secondLength = Math.Sqrt(second.LengthSquared);
        return firstLength > 0 && double.IsFinite(firstLength) && secondLength > 1e-7 && double.IsFinite(secondLength) &&
            first.Scale(1 / firstLength).Dot(second.Scale(1 / secondLength)) < -0.95;
    }

    private bool IsStandalonePolylineWire(BrepEdgeId edge, BrepEdge entity) =>
        _edges.Length == 1 && _faces.Length == 0 && _loops.Length == 0 && _vertices.Length == 2 &&
        _vertices[0].Point != _vertices[1].Point &&
        entity.StartVertex is { } first && entity.EndVertex is { } last &&
        first != last && (uint)first.Index < 2 && (uint)last.Index < 2 &&
        _shells is [{ Region.Index: 0, Vertex: null } shell] && shell.Faces.IsEmpty &&
        shell.WireEdges.Length == 1 && shell.WireEdges[0] == edge &&
        _regions is [{ IsExterior: true } exterior] && exterior.Shells.Length == 1 &&
        exterior.Shells[0].Index == 0 && GetRadialEdgeUses(edge).IsEmpty;

    private static double MeasureStandalonePolylineLength(Polyline3d polyline, ParameterInterval active,
        out ParameterInterval? collapsed, CancellationToken cancellationToken)
    {
        var length = new CompensatedSum();
        collapsed = null;
        var points = polyline.Points;
        for (var i = 0; i < points.Length - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (points[i] == points[i + 1])
            {
                // Native validates the whole marked carrier even if a collapsed piece is outside the edge trim.
                collapsed ??= new ParameterInterval(i, i + 1);
                continue;
            }
            var start = Math.Max(i, active.Min);
            var end = Math.Min(i + 1, active.Max);
            if (start >= end)
                continue;
            var pieceLength = (end - start) * points[i + 1].OffsetFrom(points[i]).Length;
            if (!(pieceLength > 0 && double.IsFinite(pieceLength)))
                throw new ArithmeticException("The active polyline piece length exceeds the finite range.");
            length.Add(pieceLength);
        }
        if (!double.IsFinite(length.Value))
            throw new ArithmeticException("The polyline wire length exceeds the finite range.");
        return length.Value;
    }

    private static BrepEdgeGeometryIssues CheckTraceNaturalUvDomain(CurveOnSurface trace, CancellationToken cancellationToken)
    {
        // SolidCore's curve AssertValid checks the entire raw UV image against the natural support rectangle.
        const double uvTolerance = 100 * EdgeValidationZero;
        const BrepEdgeGeometryIssues outside = BrepEdgeGeometryIssues.CurveOnSurfaceUvOutsideNaturalDomain;
        var support = trace.Surface.ActiveSurfaceBounds;
        var min = new Point2d(support.Min.X - uvTolerance, support.Min.Y - uvTolerance);
        var max = new Point2d(support.Max.X + uvTolerance, support.Max.Y + uvTolerance);
        var uv = trace.ParameterCurve;
        var controls = uv.ControlPoints;
        if (uv.Degree == 1)
        {
            // Each nonempty span's two Cartesian controls are its exact endpoint limits, also with positive weights.
            var knots = uv.Knots;
            for (var i = 1; i < controls.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (knots[i] < knots[i + 1] && (!Contains(controls[i - 1]) || !Contains(controls[i])))
                    return outside;
            }
            return BrepEdgeGeometryIssues.None;
        }

        if (uv.IsClamped && (!Contains(controls[0]) || !Contains(controls[^1])))
            return outside;
        var contained = true;
        foreach (var point in controls)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (Contains(point))
                continue;
            contained = false;
            break;
        }
        if (contained)
            return BrepEdgeGeometryIssues.None;

        const long proofWorkBudget = 1L << 20;
        var order = uv.Degree + 1L;
        var interpolationWork = order * order;
        // Extracting one span evaluates one blossom per control. Reserve the additional work of the
        // extractor's four levels of positive-weight refinement as well as the endpoint evaluations.
        var spanWorkFactor = order + 16;
        if (interpolationWork > proofWorkBudget / spanWorkFactor)
            return BrepEdgeGeometryIssues.UnmeasuredCurve;
        var spanWork = interpolationWork * spanWorkFactor;
        var remainingWork = proofWorkBudget - 2 * interpolationWork - 3L * controls.Length;
        var sourceKnots = uv.Knots;
        for (var span = uv.Degree; span < controls.Length; span++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sourceKnots[span] >= sourceKnots[span + 1])
                continue;
            if (remainingWork < spanWork)
                return BrepEdgeGeometryIssues.UnmeasuredCurve;
            remainingWork -= spanWork;
        }

        var range = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
        cancellationToken.ThrowIfCancellationRequested();
        var extracted = CertifiedCurveSegments.TryReadProfile(uv, range, out var nets);
        cancellationToken.ThrowIfCancellationRequested();
        if (!extracted)
            return BrepEdgeGeometryIssues.UnmeasuredCurve;

        const int maximumDepth = 24;
        var bisectionWork = 2 * interpolationWork;
        var remainingBisections = 1024;
        var unmeasured = false;
        var pending = new Stack<(RoundedSplineControl[] Net, int Depth)>();
        foreach (var net in nets)
        {
            pending.Push((net, 0));
            while (pending.TryPop(out var part))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var encloses = true;
                var finite = true;
                for (var i = 0; i < part.Net.Length; i++)
                {
                    var control = part.Net[i];
                    var u = control.X.TightDivide(control.Weight);
                    var v = control.Y.TightDivide(control.Weight);
                    if (!(control.Weight.Low > 0 && u.IsFinite && v.IsFinite))
                    {
                        encloses = false;
                        finite = false;
                        continue;
                    }
                    // Only a Bezier endpoint is an actual curve point. Interior controls can lie outside a valid curve.
                    if ((i == 0 || i == part.Net.Length - 1) &&
                        (u.High < min.X || u.Low > max.X || v.High < min.Y || v.Low > max.Y))
                        return outside;
                    encloses &= u.Low >= min.X && u.High <= max.X && v.Low >= min.Y && v.High <= max.Y;
                }
                if (encloses)
                    continue;
                if (!finite || part.Net.Length == 1 || part.Depth == maximumDepth || remainingBisections == 0 ||
                    remainingWork < bisectionWork)
                {
                    unmeasured = true;
                    continue;
                }

                remainingBisections--;
                remainingWork -= bisectionWork;
                var (left, right) = SplineControlNet.SplitBezier<RoundedSplineControl>(part.Net, .5);
                pending.Push((right, part.Depth + 1));
                pending.Push((left, part.Depth + 1));
            }
        }
        return unmeasured ? BrepEdgeGeometryIssues.UnmeasuredCurve : BrepEdgeGeometryIssues.None;

        bool Contains(Point3d point) =>
            point.X >= min.X && point.X <= max.X && point.Y >= min.Y && point.Y <= max.Y;
    }

    private static double MeasureEdgeValidationLength(ParameterInterval domain, Func<double, SplineKnotSide, Point3d> evaluate,
        CancellationToken cancellationToken)
    {
        const int segments = 5;
        var length = 0d;
        var previous = evaluate(domain.Min, SplineKnotSide.Right);
        for (var i = 1; i <= segments; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = i == segments ? evaluate(domain.Max, SplineKnotSide.Left)
                : evaluate(domain.Evaluate((double)i / segments), SplineKnotSide.Right);
            length += point.OffsetFrom(previous).Length;
            previous = point;
        }
        if (!double.IsFinite(length))
            throw new ArithmeticException("The sampled curve length exceeds the finite range.");
        return length;
    }
}
