// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmPrimitiveCreation::CreateRotationalSweep and SmRotationalSweepGeometry in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Revolves spline profile curves into a boundary representation.</summary>
    /// <param name="curves">The bounded profile curves. Closed planar loops supply radial cap boundaries.</param>
    /// <param name="axisPoint">A finite point on the axis.</param>
    /// <param name="axisDirection">The finite nonzero direction of the axis. Rotation follows the right-hand rule.</param>
    /// <param name="sweepDegrees">A positive sweep angle of at most 360 degrees, per step.</param>
    /// <param name="repetitions">The number of sweep steps, at most 4096 for a partial angle. Their total may not exceed one turn.</param>
    /// <param name="capEnds">Whether to add the radial cap faces for a single partial turn whose profile bounds planar regions.</param>
    /// <param name="tolerance">The positive model-space distance for joining profile vertices and detecting axis incidence.</param>
    /// <returns>The swept B-rep with shared orbit and profile edges.</returns>
    /// <remarks>Multiple steps support open profiles and closed profiles without radial line segments.
    /// A full turn shares the final station with the first and omits radial caps.
    /// For a capped partial turn, the guard bounds how far each profile region can lift from its starting plane.</remarks>
    /// <exception cref="ArgumentException">The axis or profile is invalid, the axis crosses a profile region,
    /// a capped profile region stays within tolerance of its starting plane, or a repeated closed profile has a radial line segment.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle, repetition count, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A sweep transform or geometry exceeds double precision.</exception>
    public static Brep CreateRotationalSweep(ReadOnlySpan<BSplineCurve> curves, Point3d axisPoint, Vector3d axisDirection,
        double sweepDegrees, int repetitions = 1, bool capEnds = false, double tolerance = 1e-5)
    {
        if (!axisPoint.IsFinite || !axisDirection.TryNormalizeDirection(out var axis))
            throw new ArgumentException("Supply a finite point and a nonzero direction for the rotation axis.", nameof(axisDirection));
        if (!(sweepDegrees > SolidEffectiveZero && sweepDegrees <= 360))
            throw new ArgumentOutOfRangeException(nameof(sweepDegrees));
        if (repetitions < 0)
            throw new ArgumentOutOfRangeException(nameof(repetitions));
        if (sweepDegrees >= FullSweepThreshold)
        {
            repetitions = 1;
            sweepDegrees = 360;
            capEnds = false;
        }
        if (capEnds && repetitions != 1)
            throw new ArgumentOutOfRangeException(nameof(repetitions));
        ValidateMovingSweepRepetitions(repetitions);
        var closedTurn = SweepPathQueries.IsRotationSweepClosedDegrees(sweepDegrees, repetitions);

        var axisFrame = Frame3d.FromPlane(axis, 0).Translate(axisPoint.OffsetFrom(default));
        var profile = PrepareSweepProfile(curves, tolerance, point => axis.Cross(point.OffsetFrom(axisPoint)), SnapToAxis);
        var boundary = new SolidBoundary();
        if (repetitions == 0)
            return boundary.BuildSweep();
        RejectInvalidRotationAxis(profile, axisFrame, capEnds, tolerance);
        if (sweepDegrees == 360 && profile.Edges.Length == 1 &&
            profile.Edges[0].Curve.TryReadOffsetCircle(tolerance, out var arc, out var span) &&
            Math.Abs(span - Math.PI) <= 1e-7 &&
            OnAxis(profile.Vertices[profile.Edges[0].Start]) && OnAxis(profile.Vertices[profile.Edges[0].End]))
            return CreateSphere(arc.Frame, arc.Radius);

        var onAxis = profile.Edges.Select(edge => CurveOnAxis(edge.Curve)).ToArray();
        var radialLines = profile.Edges.Select(edge =>
            IsRadialLine(edge.Curve, profile.Vertices[edge.Start], profile.Vertices[edge.End])).ToArray();
        if (repetitions > 1 && profile.CapFrame.HasValue && radialLines.Contains(true))
            throw new ArgumentException("A closed planar profile with a radial line requires a single rotational step.", nameof(curves));

        var used = new bool[profile.Vertices.Length];
        for (var i = 0; i < profile.Edges.Length; i++)
        {
            if (onAxis[i] && !capEnds)
                continue;
            var edge = profile.Edges[i];
            used[edge.Start] |= sweepDegrees != 360 || !radialLines[i] || !OnAxis(profile.Vertices[edge.Start]);
            used[edge.End] |= sweepDegrees != 360 || !radialLines[i] || !OnAxis(profile.Vertices[edge.End]);
        }
        var firstIds = new BrepVertexId[used.Length];
        for (var i = 0; i < used.Length; i++)
            if (used[i])
                firstIds[i] = boundary.AddVertex(profile.Vertices[i]);
        var firstEdges = StationEdges(firstIds, 0, reuse: null);
        if (capEnds && profile.CapFrame is { } startCap)
            AddProfileCaps(boundary, profile, startCap, firstEdges, reverse: false);

        var current = firstIds;
        var currentEdges = firstEdges;
        for (var band = 0; band < repetitions; band++)
        {
            var start = band * sweepDegrees;
            var end = (band + 1) * sweepDegrees;
            var useFirst = closedTurn && band + 1 == repetitions;
            var following = useFirst ? firstIds : StationVertices(end);
            var followingEdges = useFirst ? firstEdges : StationEdges(following, end, firstEdges);
            var orbits = new SweepVertex[firstIds.Length];
            for (var i = 0; i < orbits.Length; i++)
            {
                BrepEdgeId? edge = null;
                if (used[i] && !OnAxis(profile.Vertices[i]))
                {
                    var point = profile.Vertices[i];
                    var rotated = Rotate(point, start);
                    var center = AxisProjection(point);
                    var radial = rotated.OffsetFrom(center);
                    var frame = MakeFrame(center, radial, axis.Cross(radial));
                    var orbit = new CircularArc3d(new(frame, radial.Length), 0, sweepDegrees * (Math.PI / 180)).ToBSplineCurve();
                    if (capEnds && !closedTurn && profile.CapFrame.HasValue)
                        orbit = BindCappedRotationalOrbit(orbit, boundary.GetPoint(current[i]), boundary.GetPoint(following[i]), tolerance);
                    edge = boundary.AddSplineEdge(orbit, current[i], following[i]);
                }
                orbits[i] = new(current[i], following[i], edge, null);
            }

            for (var i = 0; i < profile.Edges.Length; i++)
            {
                var generator = profile.Edges[i];
                if (onAxis[i])
                    continue;
                var lower = orbits[generator.Start];
                var upper = orbits[generator.End];
                var from = profile.Vertices[generator.Start];
                var to = profile.Vertices[generator.End];
                if (radialLines[i])
                {
                    AddPlanarRotation(boundary, lower, upper, currentEdges[i], followingEdges[i], axisFrame,
                        AxisProjection(from), from.OffsetFrom(AxisProjection(from)).Length < to.OffsetFrom(AxisProjection(to)).Length,
                        fullTurn: sweepDegrees == 360);
                }
                else
                {
                    var surface = BSplineSurface.CreateRevolutionSector(generator.Curve, axisFrame, new(start, end));
                    AddSweptFace(boundary, surface, lower, upper, currentEdges[i], followingEdges[i]);
                }
            }
            current = following;
            currentEdges = followingEdges;
        }

        if (capEnds && profile.CapFrame is { } endCap)
        {
            var moved = MakeFrame(Rotate(endCap.Origin, sweepDegrees), RotateVector(endCap.XAxis, sweepDegrees),
                RotateVector(endCap.YAxis, sweepDegrees));
            AddProfileCaps(boundary, profile, moved, currentEdges, reverse: true);
        }
        return boundary.BuildSweep();

        Point3d AxisProjection(Point3d point) => axisPoint.Along(axis, point.OffsetFrom(axisPoint).Dot(axis));

        bool OnAxis(Point3d point) => point.OffsetFrom(AxisProjection(point)).Length <= tolerance;

        Point3d SnapToAxis(Point3d point) => OnAxis(point) ? AxisProjection(point) : point;

        bool CurveOnAxis(BSplineCurve curve)
        {
            foreach (var point in curve.ControlPoints)
                if (!OnAxis(point))
                    return false;
            return true;
        }

        bool IsRadialLine(BSplineCurve curve, Point3d from, Point3d to)
        {
            if (curve.Degree != 1 || curve.ControlPoints.Length != 2)
                return false;

            // SolidCore's planar shortcut also checks the angle with the rotation axis.
            // The lower bound is below sin(1e-4 degrees) by the cubic Taylor bound.
            const double perpendicularSineLower = 1.74532925199344e-6;
            var chord = new RoundedVector3d(to) - new RoundedVector3d(from);
            var direction = new RoundedVector3d(axis);
            var length = chord.ScaledLength();
            var height = chord.Dot(direction).TightDivide(direction.ScaledLength());
            if (!height.IsFinite || height.Magnitude > tolerance || !(length.Low > 0))
                return false;

            var axialFraction = ((RoundedInterval)height.Magnitude).TightDivide(length);
            return axialFraction.IsFinite && axialFraction.High < perpendicularSineLower;
        }

        Point3d Rotate(Point3d point, double angle) =>
            axisPoint.Along(RotateVector(point.OffsetFrom(axisPoint), angle), 1);

        Vector3d RotateVector(Vector3d vector, double angle)
        {
            var local = axisFrame.ToLocal(vector);
            var (sin, cos) = double.SinCosPi(angle / 180);
            return axisFrame.ToWorld(new Vector3d(local.X * cos - local.Y * sin, local.X * sin + local.Y * cos, local.Z));
        }

        BrepVertexId[] StationVertices(double angle)
        {
            var vertices = new BrepVertexId[firstIds.Length];
            for (var i = 0; i < vertices.Length; i++)
                if (used[i])
                    vertices[i] = OnAxis(profile.Vertices[i]) ? firstIds[i] : boundary.AddVertex(Rotate(profile.Vertices[i], angle));
            return vertices;
        }

        BrepEdgeId[] StationEdges(BrepVertexId[] vertices, double angle, BrepEdgeId[]? reuse)
        {
            var edges = new BrepEdgeId[profile.Edges.Length];
            for (var i = 0; i < edges.Length; i++)
            {
                var edge = profile.Edges[i];
                if (onAxis[i] && !capEnds || sweepDegrees == 360 && radialLines[i])
                    continue;
                if (reuse is not null && onAxis[i])
                {
                    edges[i] = reuse[i];
                    continue;
                }
                var curve = angle == 0 ? edge.Curve : MapProfile(edge.Curve, point => Rotate(point, angle));
                edges[i] = boundary.AddSplineEdge(curve, vertices[edge.Start], vertices[edge.End]);
            }
            return edges;
        }
    }

    private static BSplineCurve BindCappedRotationalOrbit(BSplineCurve orbit, Point3d start, Point3d end, double tolerance)
    {
        var first = orbit.ControlPoints[0];
        var last = orbit.ControlPoints[^1];
        if (first == start && last == end || !orbit.IsClamped)
            return orbit;
        var scale = Math.Max(1, Math.Max(start.MaximumMagnitude, end.MaximumMagnitude));
        var reach = Math.Min(tolerance, CertifiedGeometry.Gamma(128) * scale);
        if (!CurveGapQueries.TryBoundPointDistance(first, start, out var startGap) || !(startGap <= reach) ||
            !CurveGapQueries.TryBoundPointDistance(last, end, out var endGap) || !(endGap <= reach))
            return orbit;

        // The cap station and the new orbit are separate evaluations of the same
        // rotation. Use the station already shared by the adjoining profile edges.
        // The generated arc's positive weights and basis are kept, so its edit is
        // bounded over the whole interval by the larger of the two control changes.
        if (first != start)
            orbit = orbit.WithControlPoint(0, start);
        return last == end ? orbit : orbit.WithControlPoint(orbit.ControlPoints.Length - 1, end);
    }

    private static void AddPlanarRotation(SolidBoundary boundary, SweepVertex lower, SweepVertex upper, BrepEdgeId start,
        BrepEdgeId end, Frame3d axis, Point3d center, bool outwardRadial, bool fullTurn)
    {
        var frame = outwardRadial ? MakeFrame(center, axis.YAxis, axis.XAxis) : MakeFrame(center, axis.XAxis, axis.YAxis);
        var bounds = Bounds2d.Empty;
        BrepEdgeUse Use(BrepEdgeId edge, bool reverse)
        {
            var trim = ProjectCurve(boundary.GetSplineEdge(edge), frame);
            foreach (var point in trim.ControlPoints)
                bounds = bounds.Include(new Point2d(point.X, point.Y));
            return new(edge, reverse, trim);
        }

        var outer = outwardRadial ? upper.Orbit : lower.Orbit;
        var inner = outwardRadial ? lower.Orbit : upper.Orbit;
        if (fullTurn)
        {
            if (outer is not { } outerId)
                throw new ArithmeticException("The planar sweep collapses to the axis.");
            BrepEdgeUse[] outerLoop = [Use(outerId, outwardRadial)];
            BrepEdgeUse[][] loops = inner is { } innerId ? [outerLoop, [Use(innerId, !outwardRadial)]] : [outerLoop];
            boundary.AddFace(CreatePlane(frame, bounds), loops);
        }
        else
        {
            var uses = new List<BrepEdgeUse>(4);
            if (lower.Orbit is { } lowerId)
                uses.Add(Use(lowerId, false));
            uses.Add(Use(end, false));
            if (upper.Orbit is { } upperId)
                uses.Add(Use(upperId, true));
            uses.Add(Use(start, true));
            boundary.AddFace(CreatePlane(frame, bounds), uses.ToArray());
        }
    }

    // SolidCore topology_sweep/engine.rs bounds the work before constructing the incremental bands.
    private static void ValidateMovingSweepRepetitions(int repetitions)
    {
        if (repetitions > 4096)
            throw new ArgumentOutOfRangeException(nameof(repetitions), "A moving sweep can execute at most 4096 steps.");
    }

    private static void RejectInvalidRotationAxis(SweepProfile profile, Frame3d axis, bool capEnds, double tolerance)
    {
        if (profile.CapFrame is not { } cap)
            return;
        var axial = cap.ToLocal(axis.ZAxis);
        var origin = cap.ToLocal(axis.Origin);
        var transverse = Math.Abs(axial.Z) > SolidEffectiveZero;
        if (!transverse && Math.Abs(origin.Z) > tolerance)
            return;

        var boundary = new SolidBoundary(tolerance);
        var vertices = Array.ConvertAll(profile.Vertices, point => boundary.AddVertex(point));
        var edges = Array.ConvertAll(profile.Edges, edge => boundary.AddSplineEdge(edge.Curve, vertices[edge.Start], vertices[edge.End]));
        AddProfileCaps(boundary, profile, cap, edges, reverse: false, analytic: true);
        var section = boundary.Build(closed: false);
        if (transverse)
        {
            var t = -origin.Z / axial.Z;
            Point2d hit = new(origin.X + axial.X * t, origin.Y + axial.Y * t);
            for (var i = 0; i < section.Faces.Length; i++)
                if (section.ClassifyFaceUv(new(i), hit, tolerance).Location == BrepFacePointLocation.Interior)
                    throw new ArgumentException("The rotation axis crosses the profile interior.", "curves");
            if (capEnds && HasFlatCappedRotation(section, cap, axis, tolerance))
                throw new ArgumentException("The capped rotation stays within tolerance of the profile plane.", "curves");
            return;
        }

        var bounds = section.GetBounds();
        var span = bounds.Size.Length;
        var planarOrigin = cap.EvaluatePlane(new(origin.X, origin.Y));
        var direction = cap.ToWorld(new Vector3d(axial.X, axial.Y, 0));
        var center = planarOrigin.Along(direction, bounds.Midpoint.OffsetFrom(planarOrigin).Dot(direction));
        var segment = new LineSegment3d(center.Along(direction, -span), center.Along(direction, span));
        for (var i = 0; i < section.Faces.Length; i++)
            if (section.FaceHasInteriorAlongSegment(new(i), segment, tolerance))
                throw new ArgumentException("The rotation axis crosses the profile interior.", "curves");
    }

    private static bool HasFlatCappedRotation(Brep section, Frame3d plane, Frame3d axis, double tolerance)
    {
        var planeOrigin = new RoundedVector3d(plane.Origin);
        var axisOrigin = new RoundedVector3d(axis.Origin) - planeOrigin;
        var normal = new RoundedVector3d(plane.ZAxis);
        var direction = new RoundedVector3d(axis.ZAxis);
        var normalLength = normal.ScaledLength();
        var distanceAlongAxis = ((RoundedInterval)0).TightSubtract(normal.Dot(axisOrigin))
            .TightDivide(normal.Dot(direction));
        var pierce = axisOrigin + direction * distanceAlongAxis;
        var sineTilt = normal.Cross(direction).ScaledLength()
            .TightDivide(normalLength.TightMultiply(direction.ScaledLength()));
        if (!pierce.IsFinite || !sineTilt.IsFinite)
            return false;

        // SolidCore #22036 bounds the normal component of a turn with Rodrigues' formula.
        // The outward-rounded factor bounds the two angle terms for a whole turn.
        var liftPerUnit = sineTilt.TightMultiply(Math.BitIncrement(1 + Math.Sqrt(2)));
        for (var i = 0; i < section.Faces.Length; i++)
        {
            var edges = section.GetFaceEdgeIds(new(i));
            if (edges.Length == 0)
                continue;

            // The positive-weight spline hulls enclose each edge, and the outer hull also
            // encloses the projected cap. Add the profile's initial distance from the plane.
            var deviation = 0d;
            var reach = 0d;
            foreach (var edge in edges)
            {
                var curve = (BSplineCurve)section.GetEdge(edge).Curve;
                foreach (var control in curve.ControlPoints)
                {
                    var point = new RoundedVector3d(control) - planeOrigin;
                    deviation = Math.Max(deviation, point.Dot(normal).TightDivide(normalLength).Magnitude);
                    reach = Math.Max(reach, (point - pierce).ScaledLength().High);
                }
            }

            var lift = liftPerUnit.TightMultiply(reach).TightAdd(deviation);
            if (lift.IsFinite && lift.High <= tolerance)
                return true;
        }
        return false;
    }
}
