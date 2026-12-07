// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmRotationalSweepGeometry and the selected-topology route of SmTopologySweep, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Revolves selected B-rep topology about an axis.</summary>
    /// <param name="source">The snapshot that owns the selection.</param>
    /// <param name="selection">The source faces, edges, and vertices to revolve.</param>
    /// <param name="axisPoint">A finite point on the rotation axis.</param>
    /// <param name="axisDirection">The finite nonzero direction defining a right-handed rotation.</param>
    /// <param name="sweepDegrees">A signed angle in degrees with magnitude at most 360.</param>
    /// <param name="stitch">Whether to join matching source and revolved boundaries.</param>
    /// <param name="tolerance">The positive model distance for axis incidence and stitching.</param>
    /// <returns>The source geometry and the resulting revolved topology in one snapshot.</returns>
    /// <remarks>Vertex orbits and revolved walls share topology when stitched. Axis vertices
    /// remain fixed. An empty selection or zero angle returns the input snapshot.
    /// A full turn has no terminal copy of the selected face.</remarks>
    /// <exception cref="ArgumentNullException">The source or selection is null.</exception>
    /// <exception cref="ArgumentException">The axis or selection is invalid, or a selected edge crosses
    /// the axis or sweeps tangentially through itself.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The revolved geometry or its incidence cannot be represented.</exception>
    public static Brep CreateNonManifoldRotationalSweep(Brep source, BrepSweepSelection selection, Point3d axisPoint,
        Vector3d axisDirection, double sweepDegrees, bool stitch = true, double tolerance = 1e-5) =>
        CreateNonManifoldRotationalSweep(source, selection, axisPoint, axisDirection, sweepDegrees,
            stitch ? BrepSweepJoin.Stitch : BrepSweepJoin.Separate, tolerance);

    /// <summary>Revolves selected topology using the specified join mode.</summary>
    /// <param name="source">The snapshot that owns the selection.</param>
    /// <param name="selection">The source faces, edges, and vertices to revolve.</param>
    /// <param name="axisPoint">A finite point on the rotation axis.</param>
    /// <param name="axisDirection">The finite nonzero direction defining a right-handed rotation.</param>
    /// <param name="sweepDegrees">A signed angle in degrees with magnitude at most 360.</param>
    /// <param name="join">How the generated topology is joined to the source.</param>
    /// <param name="tolerance">The positive model-space sewing and contact tolerance.</param>
    /// <param name="cancellationToken">Cancels sweep construction or imprints.</param>
    /// <returns>The source and the generated topology in one immutable snapshot.</returns>
    /// <remarks>Piecewise assembly retains source material and the generated interfaces. When the
    /// contribution has only orbits, its contacts are imprinted and independent orbits stay outside the result.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The angle, join mode, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static Brep CreateNonManifoldRotationalSweep(Brep source, BrepSweepSelection selection, Point3d axisPoint,
        Vector3d axisDirection, double sweepDegrees, BrepSweepJoin join, double tolerance = 1e-5,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(selection);
        if (!ReferenceEquals(source, selection.Source))
            throw new ArgumentException("The sweep selection belongs to a different B-rep snapshot.", nameof(selection));
        if (!axisPoint.IsFinite || !axisDirection.TryNormalizeDirection(out var axis))
            throw new ArgumentException("Supply a finite point and a nonzero direction for the rotation axis.", nameof(axisDirection));
        var magnitude = Math.Abs(sweepDegrees);
        if (!(magnitude <= 360))
            throw new ArgumentOutOfRangeException(nameof(sweepDegrees));
        if (!(tolerance > 0 && double.IsFinite(tolerance * 2)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!Enum.IsDefined(join))
            throw new ArgumentOutOfRangeException(nameof(join));
        cancellationToken.ThrowIfCancellationRequested();
        if (magnitude == 0 || (selection.Faces.IsEmpty && selection.Edges.IsEmpty && selection.Vertices.IsEmpty))
            return source;

        var direction = sweepDegrees < 0 ? axis.Scale(-1) : axis;
        var frame = Frame3d.FromPlane(direction, 0).Translate(axisPoint.OffsetFrom(default));
        var transform = magnitude == 360 ? Transform3d.Identity :
            Transform3d.Identity.Rotate(axisPoint, direction, magnitude * (Math.PI / 180));
        return new SelectedTopologySweep(source, default, tolerance, new(frame, magnitude, transform))
            .Build(selection, join, cancellationToken);
    }

    private sealed record SweepRotation(Frame3d Axis, double Degrees, Transform3d Transform)
    {
        public bool Closed => Degrees == 360;

        public Vector3d Velocity(Point3d point) => Axis.ZAxis.Cross(point.OffsetFrom(Axis.Origin));

        public bool Fixed(Point3d point, double tolerance) => Velocity(point).Length <= tolerance;

        public bool Fixed(BSplineCurve curve, double tolerance)
        {
            foreach (var point in curve.ControlPoints)
                if (!Fixed(point, tolerance))
                    return false;
            return true;
        }

        public BSplineCurve Orbit(Point3d point)
        {
            var center = Axis.Origin.Along(Axis.ZAxis, point.OffsetFrom(Axis.Origin).Dot(Axis.ZAxis));
            var radial = point.OffsetFrom(center);
            var frame = MakeFrame(center, radial, Axis.ZAxis.Cross(radial));
            return new CircularArc3d(new(frame, radial.Length), 0, Degrees * (Math.PI / 180)).ToBSplineCurve();
        }
    }

    private sealed partial class SelectedTopologySweep
    {
        private readonly Dictionary<(BrepVertexId, BrepVertexId), List<BrepEdgeId>> _orbitEdges = [];

        private BrepVertexId FindEndVertex(BrepVertexId id)
        {
            var rotation = _rotation!;
            var point = _source.GetVertex(id).Point;
            if (rotation.Closed || rotation.Fixed(point, _tolerance))
                return id;

            var end = _endTransform.Transform(point);
            for (var i = 0; i < _source.Vertices.Length; i++)
                if (_source.Vertices[i].Point.OffsetFrom(end).Length <= _tolerance)
                    return new(i);
            foreach (var vertex in _translatedVertices.Values)
                if (_boundary.GetPoint(vertex).OffsetFrom(end).Length <= _tolerance)
                    return vertex;

            // A swept endpoint can land in the interior of an existing straight trim.
            var result = _boundary.AddVertex(end, allowCoincident: true);
            var edgeCount = _boundary.EdgeCount;
            for (var i = 0; i < edgeCount; i++)
            {
                var edgeId = new BrepEdgeId(i);
                var edge = _boundary.GetEdge(edgeId);
                if (edge.Curve is not (Line3d or LineSegment3d) ||
                    edge.StartVertex is not { } first || edge.EndVertex is not { } last)
                    continue;
                var a = _boundary.GetPoint(first);
                var chord = _boundary.GetPoint(last).OffsetFrom(a);
                if (!chord.TryNormalizeDirection(out var direction))
                    continue;
                var offset = end.OffsetFrom(a);
                var travel = offset.Dot(direction);
                var length = chord.Length;
                if (travel > _tolerance && length - travel > _tolerance &&
                    offset.Subtract(direction.Scale(travel)).Length <= _tolerance)
                    SplitStraightEdge(edgeId, result, travel / length);
            }
            return result;
        }

        private bool TryReuseRotatedEdge(BrepEdgeId sourceId, BrepVertexId start, BrepVertexId end, out SweepEdgeImage image)
        {
            var sourceEdge = _source.GetEdge(sourceId);
            for (var i = 0; i < _boundary.EdgeCount; i++)
            {
                var id = new BrepEdgeId(i);
                var edge = _boundary.GetEdge(id);
                if (edge.StartVertex == start && edge.EndVertex == end && Matches(false))
                {
                    image = new(id, false);
                    return true;
                }
                if (edge.StartVertex == end && edge.EndVertex == start && Matches(true))
                {
                    image = new(id, true);
                    return true;
                }

                bool Matches(bool reverse)
                {
                    foreach (var fraction in SweepInteriorSites)
                    {
                        var target = _endTransform.Transform(sourceEdge.Curve.Evaluate(sourceEdge.Interval.Evaluate(fraction)));
                        var p = edge.Curve.Evaluate(edge.Interval.Evaluate(reverse ? 1 - fraction : fraction));
                        if (p.OffsetFrom(target).Length > _tolerance)
                            return false;
                    }
                    return true;
                }
            }
            image = default;
            return false;
        }

        private List<SweepRail> StitchOrbit(BrepVertexId id)
        {
            var rotation = _rotation!;
            var point = _source.GetVertex(id).Point;
            if (rotation.Fixed(point, _tolerance))
                return [];

            var end = TranslateVertex(id);
            if (!rotation.Closed && end == id)
                return [];
            var orbit = rotation.Orbit(point);
            var origin = rotation.Axis.ToLocal(point);
            var radius = double.Hypot(origin.X, origin.Y);
            var startAngle = Math.Atan2(origin.Y, origin.X);
            var sweep = rotation.Degrees * (Math.PI / 180);
            var stops = new List<(double Parameter, BrepVertexId Id)> { (0, id), (1, end) };
            for (var i = 0; i < _boundary.VertexCount; i++)
            {
                var candidate = new BrepVertexId(i);
                if (candidate == id || candidate == end)
                    continue;
                var p = _boundary.GetPoint(candidate);
                var local = rotation.Axis.ToLocal(p);
                if (Math.Abs(local.Z - origin.Z) > _tolerance ||
                    Math.Abs(double.Hypot(local.X, local.Y) - radius) > _tolerance)
                    continue;

                var angle = Math.Atan2(local.Y, local.X) - startAngle;
                if (angle <= 0)
                    angle += Math.Tau;
                if (angle <= _tolerance / radius || angle >= sweep - _tolerance / radius)
                    continue;
                if (orbit.DropPoint(p, new(InitialParameter: angle / sweep)).Solution is { } drop && drop.Distance <= _tolerance)
                    stops.Add((drop.Parameters.Min, candidate));
            }
            stops.Sort((a, b) => a.Parameter.CompareTo(b.Parameter));

            var rails = new List<SweepRail>(stops.Count - 1);
            var previous = stops[0];
            foreach (var stop in stops.Skip(1))
            {
                if ((stop.Parameter - previous.Parameter) * radius * sweep <= _tolerance && stop.Parameter != 1)
                    continue;
                var interval = new ParameterInterval(previous.Parameter, stop.Parameter);
                rails.Add(AddOrbitSpan(orbit, interval, previous.Id, stop.Id));
                previous = stop;
            }
            return rails;
        }

        private SweepRail AddOrbitSpan(BSplineCurve curve, ParameterInterval interval, BrepVertexId from, BrepVertexId to)
        {
            if (!_orbitEdges.TryGetValue((from, to), out var candidates) && !_orbitEdges.TryGetValue((to, from), out candidates))
                _orbitEdges.Add((from, to), candidates = []);
            foreach (var id in candidates)
            {
                var edge = _boundary.GetEdge(id);
                var reversed = edge.StartVertex != from;
                if (SweepInteriorSites.All(site => edge.Curve.Evaluate(edge.Interval.Evaluate(reversed ? 1 - site : site))
                    .OffsetFrom(curve.Evaluate(interval.Evaluate(site))).Length <= _tolerance))
                    return new(id, reversed, interval.Min, interval.Max, Existing: true);
            }
            var result = _boundary.AddEdge(curve, interval, from, to);
            candidates.Add(result);
            return new(result, false, interval.Min, interval.Max, Existing: false);
        }

        private List<SweepRail> DetachedRails(BrepVertexId source, BrepVertexId from, BrepVertexId to)
        {
            if (_rotation is null)
                return [LocalRail(from, to, 0)];
            var point = _source.GetVertex(source).Point;
            if (_rotation.Fixed(point, _tolerance))
                return [];
            var orbit = _rotation.Orbit(point);
            return [new(_boundary.AddSplineEdge(orbit, from, to), false, 0, 1, Existing: false)];
        }

        private BrepVertexId DetachedEndVertex(BrepVertexId source, BrepVertexId from) =>
            _rotation is { } rotation && (rotation.Closed || rotation.Fixed(_source.GetVertex(source).Point, _tolerance))
                ? from : NewTranslatedVertex(source);

        private List<BrepEdgeId> AddDetachedWire(BrepVertexId source)
        {
            var point = _source.GetVertex(source).Point;
            if (_rotation?.Fixed(point, _tolerance) == true)
                return [];
            var from = _boundary.AddVertex(point, allowCoincident: true);
            return DetachedRails(source, from, DetachedEndVertex(source, from)).Select(rail => rail.Edge).ToList();
        }

        private void ValidateRotatingProfile(BSplineCurve profile)
        {
            var rotation = _rotation!;
            if (profile.TryReadOffsetLine(_tolerance / 1000, out _))
            {
                var a = rotation.Axis.ToLocal(profile.ControlPoints[0]);
                var b = rotation.Axis.ToLocal(profile.ControlPoints[^1]);
                var direction = new Vector2d(b.X - a.X, b.Y - a.Y);
                var radialLength = double.Hypot(direction.X, direction.Y);
                if (radialLength > _tolerance)
                {
                    var axisCrossing = -(a.X * direction.X + a.Y * direction.Y) / (radialLength * radialLength);
                    var radius = double.Hypot(a.X + axisCrossing * direction.X, a.Y + axisCrossing * direction.Y);
                    var endBand = _tolerance / radialLength;
                    if (axisCrossing > endBand && axisCrossing < 1 - endBand)
                    {
                        if (radius <= _tolerance)
                            throw new ArgumentException("Split a selected edge at its interior crossing of the rotation axis.");
                        if (Math.Abs(b.Z - a.Z) <= _tolerance)
                            throw new ArgumentException("A selected edge is tangent to the rotation at an interior position.");
                    }
                }
            }
            else if (profile.TryReadOffsetCircle(_tolerance / 1000, out var circle, out _) &&
                rotation.Fixed(circle.Frame.Origin, _tolerance) &&
                circle.Frame.ZAxis.Cross(rotation.Axis.ZAxis).Length <= SolidEffectiveZero)
                throw new ArgumentException("A circular edge along the sweep orbit cannot generate a face.");
        }

        private bool TryAddFullPlanarWall(SweepRotation rotation, BSplineCurve profile, List<SweepRail> first,
            List<SweepRail> last, out BrepFaceId result)
        {
            var a = rotation.Axis.ToLocal(profile.ControlPoints[0]);
            var b = rotation.Axis.ToLocal(profile.ControlPoints[^1]);
            if (!profile.TryReadOffsetLine(_tolerance / 1000, out _) || Math.Abs(a.Z - b.Z) > _tolerance)
            {
                result = default;
                return false;
            }
            var radiusA = double.Hypot(a.X, a.Y);
            var radiusB = double.Hypot(b.X, b.Y);
            var outward = radiusA < radiusB;
            var outer = outward ? last : first;
            var inner = outward ? first : last;
            var center = rotation.Axis.ToWorld(new Point3d(0, 0, a.Z));
            var plane = outward ? MakeFrame(center, rotation.Axis.YAxis, rotation.Axis.XAxis) :
                MakeFrame(center, rotation.Axis.XAxis, rotation.Axis.YAxis);
            var radius = Math.Max(radiusA, radiusB);
            var support = CreatePlane(plane, new(-radius, -radius, radius, radius));
            var loops = inner.Count == 0 ? new[] { Project(outer, outward) } :
                [Project(outer, outward), Project(inner, !outward)];
            result = _boundary.AddTrimmedFaceLoops(support, loops);
            return true;

            BrepTrim[] Project(List<SweepRail> rails, bool reverse)
            {
                var sequence = reverse ? rails.AsEnumerable().Reverse() : rails;
                return sequence.Select(rail =>
                {
                    var edge = _boundary.GetEdge(rail.Edge);
                    var section = ((BSplineCurve)edge.Curve).Extract(edge.Interval);
                    return new BrepTrim(rail.Edge, null, rail.Reversed ^ reverse, ProjectCurve(section, plane));
                }).ToArray();
            }
        }

        private int ClassifyRotation(BrepFaceId id, BrepFaceUse exterior)
        {
            var surface = _source.GetFace(id).Surface;
            var ((u0, u1), (v0, v1)) = (surface.DomainU, surface.DomainV);
            var (point, du, dv) = surface.EvaluateWithDerivatives(double.Lerp(u0, u1, .5), double.Lerp(v0, v1, .5));
            if (!du.Cross(dv).TryNormalizeDirection(out var normal))
                return 0;
            var motion = _rotation!.Velocity(point).Dot(normal);
            return Math.Abs(motion) <= _tolerance ? 0 : (exterior.IsReversed ? -1 : 1) * Math.Sign(motion);
        }

        private static readonly double[] SweepInteriorSites = [.125, .25, .5, .75, .875];
    }
}
