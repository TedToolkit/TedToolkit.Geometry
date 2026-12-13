// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's projected point/edge and point/vertex paths in intersect/topology_solver/p1.rs
// and their combination with face searches in intersect/topology_solver/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>A projected-distance witness on a B-rep vertex, edge, or face.</summary>
public readonly record struct BrepProjectedPoint
{
    internal BrepProjectedPoint(Point3d point, BrepVertexId? vertex = null, BrepEdgeId? edge = null, double? edgeParameter = null,
        BrepFaceId? face = null, Point2d? surfaceParameters = null)
    {
        Point = point;
        Vertex = vertex;
        Edge = edge;
        EdgeParameter = edgeParameter;
        Face = face;
        SurfaceParameters = surfaceParameters;
    }

    /// <summary>Gets the model-space witness.</summary>
    public Point3d Point { get; }
    /// <summary>Gets the vertex ID for a vertex witness.</summary>
    public BrepVertexId? Vertex { get; }
    /// <summary>Gets the edge ID for an edge witness.</summary>
    public BrepEdgeId? Edge { get; }
    /// <summary>Gets the original spatial-curve parameter for an edge witness.</summary>
    /// <remarks>A witness at a trim endpoint uses the side inside the edge interval.</remarks>
    public double? EdgeParameter { get; }
    /// <summary>Gets the face ID for a face witness.</summary>
    public BrepFaceId? Face { get; }
    /// <summary>Gets the UV coordinates for a face witness.</summary>
    public Point2d? SurfaceParameters { get; }
}

public sealed partial class Brep
{
    /// <summary>Finds a projected-distance witness certified within the tolerance over this B-rep.</summary>
    /// <param name="target">The finite spatial query point.</param>
    /// <param name="projection">An orthogonal parallel projection.</param>
    /// <param name="distanceTolerance">The finite nonnegative allowed gap in projected model units.</param>
    /// <param name="point">The winning vertex, edge, or face witness on success.</param>
    /// <param name="distanceBounds">An enclosure of the global maximum projected distance on success.</param>
    /// <param name="cancellationToken">Cancels candidate generation or proof.</param>
    /// <returns>True when a feasible witness and a bound for all modeled geometry could be certified.</returns>
    /// <remarks>The search includes isolated vertices and wire edges. Faces that may improve the incumbent
    /// require exact rectangular spline trims or certified affine boundaries. A false result can mean the geometry
    /// or requested error could not be certified.</remarks>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool TryFindFarthestProjectedPoint(Point3d target, PlaneProjection3d projection, double distanceTolerance,
        out BrepProjectedPoint point, out ParameterInterval distanceBounds, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        point = default;
        distanceBounds = default;
        if (!IsProjectedFaceQueryValid(target, projection, distanceTolerance))
            return false;
        var search = new ProjectedMaximumSearch(target, projection, cancellationToken);
        for (var index = 0; index < _vertices.Length; index++)
            if (!search.TryAddVertex(new(index), _vertices[index].Point))
                return false;
        for (var index = 0; index < _edges.Length; index++)
            if (!search.TryAddEdge(new(index), _edges[index]))
                return false;
        return search.TryAddFaces(this) && search.TryFinish(distanceTolerance, out point, out distanceBounds);
    }

    /// <summary>Finds a projected-distance witness on one edge within the requested tolerance of its maximum.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="target">The finite spatial query point.</param>
    /// <param name="projection">An orthogonal parallel projection.</param>
    /// <param name="distanceTolerance">The finite nonnegative allowed gap in projected model units.</param>
    /// <param name="point">The edge witness and its original spatial-curve parameter on success.</param>
    /// <param name="distanceBounds">An enclosure of the edge maximum projected distance on success.</param>
    /// <param name="cancellationToken">Cancels candidate generation or proof.</param>
    /// <returns>True when the edge candidate and its global distance gap could be certified.</returns>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is invalid.</exception>
    public bool TryFindFarthestProjectedPointOnEdge(BrepEdgeId edge, Point3d target, PlaneProjection3d projection,
        double distanceTolerance, out BrepProjectedPoint point, out ParameterInterval distanceBounds,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireEdgeForQuery(edge);
        point = default;
        distanceBounds = default;
        if (!IsProjectedFaceQueryValid(target, projection, distanceTolerance))
            return false;
        var search = new ProjectedMaximumSearch(target, projection, cancellationToken);
        return search.TryAddEdge(edge, entity) && search.TryFinish(distanceTolerance, out point, out distanceBounds);
    }

    private sealed class ProjectedMaximumSearch(Point3d target, PlaneProjection3d projection, CancellationToken cancellationToken)
    {
        private readonly List<BSplineSurface> _surfaces = [];
        private readonly List<List<RoundedSplineControl[]>> _curves = [];
        private BrepProjectedPoint _winner;
        private double _witnessLower = double.NegativeInfinity;
        private double _knownUpper;
        private double _unresolvedFaceUpper = double.NegativeInfinity;

        internal bool TryAddVertex(BrepVertexId vertex, Point3d point)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!point.IsFinite || !AffineCurveBounds.TryGetProjectedDistance(point, target, projection.Axis, out var bounds))
                return false;
            AddWitness(new(point, vertex: vertex), bounds.Min);
            _knownUpper = Math.Max(_knownUpper, bounds.Max);
            return true;
        }

        internal bool TryAddEdge(BrepEdgeId id, BrepEdge edge)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!(edge.Interval.Length >= 0 && double.IsFinite(edge.Interval.Length)))
                return false;
            if (edge.Curve is Line3d or LineSegment3d || edge.Interval.Length == 0)
            {
                return AddEndpoint(edge.Interval.Min) && (edge.Interval.Length == 0 || AddEndpoint(edge.Interval.Max));
            }

            try
            {
                if (!CertifiedCurveSegments.TryRead(edge.Curve, edge.Interval, reversed: false, subdivisionDepth: 0, out var nets) ||
                    !TryGetCurveCandidate(id, edge, out var witness, out var distance))
                    return false;
                _curves.Add(nets);
                AddWitness(witness, distance.Min);
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }

            bool AddEndpoint(double parameter)
            {
                if (!TryReadCurveWitness(id, edge, parameter, out var at, out var location))
                    return false;
                AddWitness(at, location.Min);
                _knownUpper = Math.Max(_knownUpper, location.Max);
                return true;
            }
        }

        internal bool TryAddFaces(Brep body)
        {
            for (var index = 0; index < body._faces.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = body._faces[index];
                if (face.ProceduralBlend is not null)
                    return false;
                // With positive weights the untrimmed support lies in its control hull. Its box
                // can exclude a face before any candidate or trim proof is needed.
                var upper = face.Surface.GetControlNetBounds().TryGetProjectedDistanceBounds(new(target), projection.Axis, out var boxDistance)
                    ? boxDistance.Max : double.PositiveInfinity;
                if (upper < _witnessLower)
                    continue;
                if (body.TryFindBilinearProjectedMaximum(face, target, projection, out var hit, out var enclosure))
                    _knownUpper = Math.Max(_knownUpper, enclosure.Max);
                else
                {
                    if (!body.TryGetProjectedFaceCandidate(face, target, projection.Axis, cancellationToken, out hit, out enclosure))
                    {
                        if (TryAddAffineTrimmedFace(body, new(index), face))
                            continue;
                        // Another face may yet supply a witness that excludes this face's entire box.
                        _unresolvedFaceUpper = Math.Max(_unresolvedFaceUpper, upper);
                        continue;
                    }
                    _surfaces.Add(face.Surface);
                }
                AddWitness(new(hit.Point, face: new(index), surfaceParameters: hit.SurfaceParameters), enclosure.Min);
            }
            return true;
        }

        internal bool TryFinish(double tolerance, out BrepProjectedPoint point, out ParameterInterval bounds)
        {
            point = default;
            bounds = default;
            if (_unresolvedFaceUpper >= _witnessLower ||
                !TryGetMaximumUpperLimit(_witnessLower, tolerance, out var limit) || _knownUpper > limit)
                return false;
            foreach (var curve in _curves)
                if (!BSplineSurface.ProveProjectedCurveDistanceBound(curve, target, projection.Axis, limit, cancellationToken))
                    return false;
            foreach (var surface in _surfaces)
                if (!surface.IsProjectedDistanceBounded(target, projection.Axis, limit, cancellationToken: cancellationToken))
                    return false;
            point = _winner;
            bounds = new(_witnessLower, _curves.Count == 0 && _surfaces.Count == 0 ? _knownUpper : limit);
            return true;
        }

        internal bool TryAddAffineTrimmedFace(Brep body, BrepFaceId id, BrepFace face)
        {
            if (face.Loops.IsEmpty || !AffineBoundaryLift.TryCreate(face.Surface, out var lift))
                return false;
            var segments = new List<RoundedSplineControl[]>();
            var winner = default(BrepProjectedPoint);
            var lower = double.NegativeInfinity;
            try
            {
                foreach (var loopId in face.Loops)
                {
                    var loop = body.GetLoop(loopId);
                    if (loop.TrimCount == 0 || loop.TrimCount != loop.Edges.Length)
                        return false;
                    var first = default(Point2d);
                    var previous = default(Point2d);
                    for (var i = 0; i < loop.TrimCount; i++)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        var use = loop.Edges[i];
                        var trim = use.ParameterCurve;
                        var range = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
                        if (!(range.Length > 0 && double.IsFinite(range.Length)) ||
                            !CertifiedCurveSegments.TryReadProfile(trim, range, out var nets))
                            return false;
                        foreach (var net in nets)
                            for (var j = 0; j < net.Length; j++)
                                net[j] = lift.Map(net[j]);
                        segments.AddRange(nets);

                        var start = trim.Evaluate(use.IsReversed ? range.Max : range.Min,
                            use.IsReversed ? SplineKnotSide.Left : SplineKnotSide.Right);
                        var end = trim.Evaluate(use.IsReversed ? range.Min : range.Max,
                            use.IsReversed ? SplineKnotSide.Right : SplineKnotSide.Left);
                        var atStart = new Point2d(start.X, start.Y);
                        if (i == 0)
                            first = atStart;
                        else if (!lift.Closes(previous, atStart))
                            return false;
                        previous = new(end.X, end.Y);

                        var curve = new AffineProjectedTrim(trim, face.Surface);
                        var parameter = FindCurveMaximumParameter(curve, range);
                        var side = GetEdgeSide(range, parameter);
                        var uv = trim.Evaluate(parameter, side);
                        var parameters = new Point2d(uv.X, uv.Y);
                        if (!lift.Domain.Contains(parameters) ||
                            !CertifiedCurveSegments.TryGetPoint(trim, parameter, side, out var uvBound) ||
                            uvBound.X.Low < lift.Domain.Min.X || uvBound.X.High > lift.Domain.Max.X ||
                            uvBound.Y.Low < lift.Domain.Min.Y || uvBound.Y.High > lift.Domain.Max.Y ||
                            !AffineCurveBounds.TryGetProjectedDistance(lift.Map(new(uvBound.X, uvBound.Y, 0, 1)).Project(),
                                target, projection.Axis, out var distance))
                            continue;
                        var point = face.Surface.Evaluate(uv.X, uv.Y);
                        if (distance.Min <= lower || !distance.Contains(Project(point.OffsetFrom(target)).Length))
                            continue;
                        lower = distance.Min;
                        winner = new(point, face: id, surfaceParameters: parameters);
                    }
                    if (!lift.Closes(previous, first))
                        return false;
                }
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return false;
            }
            if (!double.IsFinite(lower))
                return false;
            // The projected norm is convex on this affine chart. A closed loop and its
            // roundoff-sized closing segments contain the modeled region in their convex hull.
            _curves.Add(segments);
            AddWitness(winner, lower);
            return true;
        }

        private void AddWitness(BrepProjectedPoint witness, double lower)
        {
            if (lower <= _witnessLower)
                return;
            _winner = witness;
            _witnessLower = lower;
        }

        private bool TryGetCurveCandidate(BrepEdgeId id, BrepEdge edge, out BrepProjectedPoint witness, out ParameterInterval bounds)
        {
            var parameter = FindCurveMaximumParameter(edge.Curve, edge.Interval);
            return TryReadCurveWitness(id, edge, parameter, out witness, out bounds);
        }

        private double FindCurveMaximumParameter(ICurve3d curve, ParameterInterval range)
        {
            var parameter = range.Min;
            var best = double.NegativeInfinity;
            if (curve is BSplineCurve spline)
            {
                var options = new CurvePointSearchOptions(CurvePointQuery.Farthest, SingleResult: true);
                foreach (var hit in spline.SolveProjectedPoint(target, projection, options, range))
                    Consider(hit.Parameters.Min);
            }
            ReadOnlySpan<double> knots = curve switch
            {
                BSplineCurve cartesian => cartesian.Knots,
                HomogeneousBSplineCurve homogeneous => homogeneous.Knots,
                CompositeCurve3d composite => composite.GetKnots(range),
                _ => [],
            };
            var start = range.Min;
            foreach (var knot in knots)
            {
                if (knot <= start || knot >= range.Max)
                    continue;
                ReadSpan(start, knot);
                Consider(Math.Max(start, Math.BitDecrement(knot)));
                start = knot;
            }
            ReadSpan(start, range.Max);
            return parameter;

            void ReadSpan(double lower, double upper)
            {
                // Conic and custom curve charts can be nonuniform. Each proposed maximum
                // is checked against the entire defining curve, including between seeds.
                for (var i = 0; i <= 16; i++)
                {
                    var t = double.Lerp(lower, upper, i / 16d);
                    Consider(t);
                    if (i is > 0 and < 16)
                        Consider(RefineCurveMaximum(curve, t, new(lower, upper)));
                }
            }

            void Consider(double t)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var value = Project(curve.Evaluate(t, GetEdgeSide(range, t)).OffsetFrom(target)).LengthSquared;
                if (double.IsFinite(value) && value > best)
                {
                    best = value;
                    parameter = t;
                }
            }
        }

        private double RefineCurveMaximum(ICurve3d curve, double parameter, ParameterInterval domain)
        {
            var value = Project(curve.Evaluate(parameter).OffsetFrom(target)).LengthSquared;
            for (var i = 0; i < 24; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var jet = curve.EvaluateJet(parameter, SplineKnotSide.Right);
                var relative = Project(jet.Position.OffsetFrom(target));
                var tangent = Project(jet.FirstDerivative);
                var gradient = relative.Dot(tangent);
                var curvature = tangent.Dot(tangent) + relative.Dot(Project(jet.SecondDerivative));
                if (!(curvature < 0 && double.IsFinite(curvature) && double.IsFinite(gradient)))
                    break;
                var next = domain.Clamp(parameter - gradient / curvature);
                if (!double.IsFinite(next) || next == parameter)
                    break;
                var nextValue = Project(curve.Evaluate(next).OffsetFrom(target)).LengthSquared;
                if (!double.IsFinite(nextValue) || nextValue < value)
                    break;
                parameter = next;
                value = nextValue;
            }
            return parameter;
        }

        private bool TryReadCurveWitness(BrepEdgeId id, BrepEdge edge, double parameter,
            out BrepProjectedPoint witness, out ParameterInterval bounds)
        {
            witness = default;
            bounds = default;
            var curve = edge.Curve;
            var side = GetEdgeSide(edge.Interval, parameter);
            RoundedVector3d position;
            if (!(side == SplineKnotSide.Right || curve is Line3d or LineSegment3d) ||
                !AffineCurveBounds.TryGetPoint(curve, parameter, out position))
            {
                if (!CertifiedCurveSegments.TryGetPoint(curve, parameter, side, out position))
                    return false;
            }
            if (!AffineCurveBounds.TryGetProjectedDistance(position, target, projection.Axis, out var distance))
                return false;
            var point = curve.Evaluate(parameter, side);
            var measured = Project(point.OffsetFrom(target)).Length;
            if (!double.IsFinite(measured) || !distance.Contains(measured))
                return false;
            witness = new(point, edge: id, edgeParameter: parameter);
            bounds = distance;
            return true;
        }

        private static SplineKnotSide GetEdgeSide(ParameterInterval range, double parameter) =>
            parameter == range.Max && range.Max > range.Min ? SplineKnotSide.Left : SplineKnotSide.Right;

        private Vector3d Project(Vector3d value) => projection.Axis.Cross(value).Cross(projection.Axis);
    }
}
