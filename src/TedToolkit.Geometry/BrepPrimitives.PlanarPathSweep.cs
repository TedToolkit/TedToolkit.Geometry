// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SolidCore's primitive/primitive_creation/p2/planar_path.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Carries bounded planar curve geometry along a planar path.</summary>
    /// <param name="profile">The bounded coplanar curves defining the section.</param>
    /// <param name="path">The bounded, connected path curves in traversal order.</param>
    /// <param name="centerProfile">Whether the section is centered at the start. False anchors its first point.</param>
    /// <param name="caps">The selected ends to cap on open paths.</param>
    /// <param name="tolerance">The positive modeling distance for connections and fitting.</param>
    /// <returns>The swept body.</returns>
    /// <seealso cref="CreateSweepAlongPlanarPath"/>
    public static Brep CreatePlanarPathSweep(ReadOnlySpan<ICurve3d> profile, ReadOnlySpan<ICurve3d> path,
        bool centerProfile = true, SweepEndCaps caps = SweepEndCaps.Both, double tolerance = Brep.DefaultTolerance) =>
        CreateSweepAlongPlanarPath(ReadSweepProfile(profile, tolerance), ReadSweepProfile(path, tolerance, nameof(path)), centerProfile, caps, tolerance);

    /// <summary>Carries planar profile curves along an ordered planar path to create a B-rep.</summary>
    /// <param name="profileCurves">Bounded coplanar splines. Closed loops can specify holes and islands.</param>
    /// <param name="pathCurves">The endpoint-connected planar path in traversal order.</param>
    /// <param name="centerProfile">Place the profile bounding-box center at the path start. False anchors its first point.</param>
    /// <param name="caps">The open path endpoints to cap when the profile bounds planar regions. Closed paths join at the seam.</param>
    /// <param name="tolerance">The positive model-space tolerance for profile and path connections and fitting.</param>
    /// <returns>The swept B-rep, including the bounded material and void regions when the boundary closes.</returns>
    /// <remarks>Each path span carries the section by an in-plane rotation. At a corner between straight spans,
    /// the adjacent surfaces meet on the bisector plane through the path joint. Inputs remain unchanged.</remarks>
    /// <exception cref="ArgumentException">A profile or path is missing, nonplanar, or invalid, or the path is disconnected.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The cap selection or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The reference lies within tolerance of the cutting line
    /// or beyond the bounded cut.</exception>
    /// <exception cref="ArithmeticException">A corner requires curved-surface intersection, a miter cannot close,
    /// cuts overlap, or the sweep cannot be represented.</exception>
    public static Brep CreateSweepAlongPlanarPath(ReadOnlySpan<BSplineCurve> profileCurves,
        ReadOnlySpan<BSplineCurve> pathCurves, bool centerProfile = true, SweepEndCaps caps = SweepEndCaps.Both,
        double tolerance = 1e-5)
    {
        if ((caps & ~SweepEndCaps.Both) != 0)
            throw new ArgumentOutOfRangeException(nameof(caps));
        var profilePieces = SplitSweepCurves(profileCurves, tolerance);
        var spanCurves = SplitSweepCurves(pathCurves, tolerance);
        var spans = Array.ConvertAll(spanCurves, curve => ReadPathSpan(curve, tolerance));
        var closed = spans[^1].End.OffsetFrom(spans[0].Start).Length <= tolerance;
        var tangent = spans[0].Entering;
        var preferred = MakeFrame(default, tangent, PreferredSweepYAxis(tangent));
        var pathNormal = FindPathPlane(spanCurves, spans[0].Start, tangent, preferred.ZAxis, tolerance);
        var joints = GetPathJoints(spans, closed, tolerance);

        var anchor = centerProfile ? GetProfileCenter(profilePieces) : profilePieces[0].ControlPoints[0];
        var profileNormal = GetPathSweepProfileNormal(profilePieces, tolerance);
        var profileToX = RotateProfileToX(profileNormal);
        var localFrame = profileToX.Then(preferred).Then(PathFrame(default, tangent, pathNormal).Inverse());
        var profile = BuildSweepProfile(profilePieces, tolerance, _ => profileNormal);
        if (profile.CapFrame is null && profilePieces is [var loop] &&
            loop.TryReadOffsetCircle(tolerance / 1000, out var circularProfile, out var sweep) && sweep == Math.Tau)
        {
            // Short chords of a small ring can be within the modeling tolerance of several nearby chords.
            var loopTolerance = circularProfile.Radius / 64;
            if (loopTolerance > 0 && loopTolerance < tolerance)
                profile = BuildSweepProfile(profilePieces, loopTolerance, _ => profileNormal);
        }
        var local = Array.ConvertAll(profile.Edges, edge => MapProfile(edge.Curve, ToLocalProfilePoint));
        var localVertices = Array.ConvertAll(profile.Vertices, ToLocalProfilePoint);
        var solidIntent = profile.CapFrame.HasValue && (closed || caps == SweepEndCaps.Both);
        if (!closed && solidIntent && profilePieces is [var ring] && profile.Edges.Length == 1 && profile.Vertices.Length == 1 &&
            spans is [var incoming, var outgoing] && incoming.IsLine && outgoing.IsLine &&
            joints[1] is { Incoming: not null, Angle: < PlanarMiterParallelAngle } joint &&
            ring.TryReadOffsetCircle(tolerance / 1000, out _, out var sweepAngle) && sweepAngle == Math.Tau)
        {
            // position_profile_curves_legacy copies and places the authored curve before any cap loop ordering.
            var positionedRing = MapProfile(ring, ToLocalProfilePoint);
            var almostStraight = TryBuildNativeUntrimmedRing(profile, positionedRing, pathNormal, incoming, outgoing, joint.Point);
            if (almostStraight is not null)
                return almostStraight;
        }

        Point3d ToLocalProfilePoint(Point3d point) => localFrame.ToWorld(point.OffsetFrom(anchor).AsPoint());

        double? miterReach = null;
        BSplineCurve[]? extendedPath = null;
        HashSet<BrepEdgeId>? arcRailsWithEndpointRoundoff = null;

        var boundary = new SolidBoundary();
        var stations = new PathSweepStation[joints.Length];
        for (var i = 0; i < stations.Length; i++)
        {
            var direction = i < spans.Length ? spans[i].Entering : spans[^1].Leaving;
            stations[i] = AddStation(joints[i], direction, i);
        }

        for (var i = 0; i < spans.Length; i++)
        {
            var span = spans[i];
            var current = stations[i];
            var next = stations[(i + 1) % stations.Length];
            var rails = new BrepEdgeId?[profile.Vertices.Length];
            for (var j = 0; j < profile.Edges.Length; j++)
            {
                var edge = profile.Edges[j];
                var first = current.Curves[j];
                var last = next.Curves[j];
                var surface = span.IsLine ? CreateMiterBand(first, last, span.Entering) :
                    span.Circle is { } circle ? BSplineSurface.CreateRevolutionSector(first, circle.Frame, new(0, span.SweepDegrees)) :
                    BSplineSurface.CreatePathFrameSweep(local[j], span.Curve, pathNormal, tolerance);
                var lower = GetRail(edge.Start, surface.DomainV.Start);
                var upper = GetRail(edge.End, surface.DomainV.End);
                AddSweptFace(boundary, surface, lower, upper, current.Edges[j], next.Edges[j]);

                SweepVertex GetRail(int vertex, double v)
                {
                    var start = current.Vertices[vertex];
                    var end = next.Vertices[vertex];
                    if (rails[vertex] is null)
                    {
                        if (span.IsLine)
                            rails[vertex] = boundary.LineUse(start, end, default, new(1, 0, 0)).Edge;
                        else
                        {
                            var rail = surface.CreateIsoCurveAtV(v);
                            if (start != end || rail.ControlPoints.IndexOfAnyExcept(rail.ControlPoints[0]) >= 0)
                            {
                                var id = boundary.AddSplineEdge(rail, start, end);
                                rails[vertex] = id;
                                if (solidIntent && !closed && span.Circle.HasValue &&
                                    (rail.ControlPoints[0] != boundary.GetPoint(start) || rail.ControlPoints[^1] != boundary.GetPoint(end)))
                                    (arcRailsWithEndpointRoundoff ??= []).Add(id);
                            }
                        }
                    }
                    return new(start, end, rails[vertex], null);
                }
            }
        }

        if (closed && profile.CapFrame is not null)
            return boundary.BuildClosedPathSweep(profile, spans.Length);
        if (!closed && profile.CapFrame is not null)
        {
            if ((caps & SweepEndCaps.Start) != 0)
                Cap(stations[0], spans[0].Entering, reverse: false);
            if ((caps & SweepEndCaps.End) != 0)
                Cap(stations[^1], spans[^1].Leaving, reverse: true);
        }
        var body = boundary.BuildSweep();
        return arcRailsWithEndpointRoundoff is null ? body
            : body.WithCoveredPlanarSweepArcRailRoundoff(arcRailsWithEndpointRoundoff, tolerance);

        PathSweepStation AddStation(PathSweepJoint joint, Vector3d direction, int station)
        {
            var frame = PathFrame(joint.Point, direction, pathNormal);
            var divisor = direction.Dot(joint.Normal);
            Point3d Place(Point3d point)
            {
                var positioned = frame.ToWorld(point);
                return positioned.Along(direction, joint.Point.OffsetFrom(positioned).Dot(joint.Normal) / divisor);
            }
            var sections = Array.ConvertAll(local, curve => MapProfile(curve, Place));
            if (joint.Incoming is { } incoming)
            {
                if (joint.Angle >= PlanarMiterParallelAngle)
                {
                    miterReach ??= GetPlanarMiterReach(profilePieces);
                    extendedPath ??= ExtendPlanarSweepPath(spanCurves, closed, miterReach.Value);
                    var previous = station == 0 ? spans.Length - 1 : station - 1;
                    var leftEnd = extendedPath[previous].Evaluate(extendedPath[previous].DomainEnd);
                    var rightStart = extendedPath[station].Evaluate(extendedPath[station].DomainStart);
                    var reach = (Incoming: leftEnd.OffsetFrom(joint.Point).Dot(incoming),
                        Outgoing: joint.Point.OffsetFrom(rightStart).Dot(direction));
                    CheckPlanarMiter(joint, incoming, direction, sections, miterReach.Value, reach, tolerance,
                        closed && station == 0, solidIntent);
                }
                else if (solidIntent)
                    CheckPlanarUntrimmedJoint(local, incoming, direction, pathNormal, tolerance);
            }
            var vertices = Array.ConvertAll(localVertices, point => boundary.AddVertex(Place(point)));
            var edges = new BrepEdgeId[sections.Length];
            for (var j = 0; j < edges.Length; j++)
                edges[j] = boundary.AddSplineEdge(sections[j], vertices[profile.Edges[j].Start], vertices[profile.Edges[j].End]);
            return new(joint.Point, vertices, sections, edges);
        }

        void Cap(PathSweepStation station, Vector3d direction, bool reverse)
        {
            var capFrame = MakeFrame(station.Point, pathNormal.Cross(direction).Scale(-1), pathNormal);
            var edges = new ProfileEdge[profile.Edges.Length];
            for (var j = 0; j < edges.Length; j++)
                edges[j] = profile.Edges[j] with { Curve = station.Curves[j] };
            AddProfileCaps(boundary, profile with { Edges = edges, CapFrame = capFrame }, capFrame, station.Edges, reverse);
        }
    }

    private static PathSweepSpan ReadPathSpan(BSplineCurve curve, double tolerance)
    {
        var (start, first) = curve.EvaluateWithDerivative(0);
        var (end, last) = curve.EvaluateWithDerivative(1, SplineKnotSide.Left);
        if (!first.TryNormalizeDirection(out var entering) || !last.TryNormalizeDirection(out var leaving))
            throw new ArgumentException("The planar path requires regular endpoint tangents.", "pathCurves");
        var line = curve.TryReadOffsetLine(tolerance / 1000, out _);
        if (!line && curve.TryReadOffsetCircle(tolerance / 1000, out var circle, out var angle))
            return new(curve, start, end, entering, leaving, false, circle, angle * (180 / Math.PI));
        return new(curve, start, end, entering, leaving, line, null, 0);
    }

    private static PathSweepJoint[] GetPathJoints(PathSweepSpan[] spans, bool closed, double tolerance)
    {
        var joints = new PathSweepJoint[spans.Length + (closed ? 0 : 1)];
        for (var i = 0; i < joints.Length; i++)
        {
            if (!closed && i == 0)
                joints[i] = new(spans[0].Start, spans[0].Entering);
            else if (i == spans.Length)
                joints[i] = new(spans[^1].End, spans[^1].Leaving);
            else
            {
                var before = spans[i == 0 ? spans.Length - 1 : i - 1];
                var after = spans[i];
                if (before.End.OffsetFrom(after.Start).Length > tolerance)
                    throw new ArgumentException("Order the path curves head to tail.", "pathCurves");
                var separation = before.Leaving.AngleTo(after.Entering);
                if (Math.PI - separation < PlanarMiterParallelAngle)
                    throw new ArgumentException("The path turns back on itself at a corner.", "pathCurves");
                if ((!before.IsLine || !after.IsLine) && before.Leaving.Subtract(after.Entering).Length > 1e-7)
                    throw new ArithmeticException("The corner requires an intersection of curved swept surfaces.");
                if (!before.Leaving.Add(after.Entering).TryNormalizeDirection(out var bisector) ||
                    bisector.Dot(after.Entering) <= SolidEffectiveZero)
                    throw new ArgumentException("A path corner reverses direction.", "pathCurves");
                joints[i] = new(after.Start, bisector, separation > 1e-7 ? before.Leaving : null, separation);
            }
        }
        return joints;
    }

    private static BSplineSurface CreateMiterBand(BSplineCurve first, BSplineCurve last, Vector3d direction)
    {
        var allPositive = true;
        for (var i = 0; i < first.ControlPoints.Length; i++)
            allPositive &= last.ControlPoints[i].OffsetFrom(first.ControlPoints[i]).Dot(direction) > 0;
        if (!allPositive)
        {
            var widths = new Point3d[first.ControlPoints.Length];
            for (var i = 0; i < widths.Length; i++)
                widths[i] = new(last.ControlPoints[i].OffsetFrom(first.ControlPoints[i]).Dot(direction), 0, 0);
            var width = new BSplineCurve(first.Degree, widths, first.Knots, first.Weights);
            var contacts = width.IntersectPlane(new(default, new(1, 0, 0)));
            if (!(width.ControlPoints[0].X > 0) || contacts.Length != 0)
                throw new ArithmeticException("The miter cuts overlap within a swept span.");
        }
        // Both sections use the same weights and knots. Interpolating their controls stays on the extrusion rulings.
        return CreateRuledSectionBand(first, last);
    }

    private static Vector3d FindPathPlane(BSplineCurve[] curves, Point3d origin, Vector3d tangent,
        Vector3d defaultNormal, double tolerance)
    {
        var cross = default(Vector3d);
        foreach (var curve in curves)
            foreach (var point in curve.ControlPoints)
            {
                var candidate = tangent.Cross(point.OffsetFrom(origin));
                if (candidate.Length > cross.Length)
                    cross = candidate;
            }
        var normal = cross.Length > tolerance && cross.TryNormalizeDirection(out var unit) ? unit : defaultNormal;
        foreach (var curve in curves)
            foreach (var point in curve.ControlPoints)
                if (!(Math.Abs(point.OffsetFrom(origin).Dot(normal)) <= tolerance))
                    throw new ArgumentException("The control points do not share a path plane within tolerance.", "pathCurves");
        return normal;
    }

    private static Vector3d GetPathSweepProfileNormal(BSplineCurve[] curves, double tolerance)
    {
        var normal = CurveLoops.TryOrder(curves, out var ordering, tolerance) ? ordering.Plane.Normal :
            InferProfileTurnNormal(curves, closed: false);
        if (normal == default)
        {
            var chord = curves[0].ControlPoints[^1].OffsetFrom(curves[0].ControlPoints[0]);
            if (!chord.TryNormalizeDirection(out var direction))
                throw new ArgumentException("The open profile requires a defined reference plane.", "profileCurves");
            normal = MakeFrame(default, direction, PreferredSweepYAxis(direction)).ZAxis;
        }
        var origin = curves[0].ControlPoints[0];
        foreach (var curve in curves)
            foreach (var point in curve.ControlPoints)
                if (!(Math.Abs(point.OffsetFrom(origin).Dot(normal)) <= tolerance))
                    throw new ArgumentException("The profile is not coplanar within tolerance.", "profileCurves");
        return normal;
    }

    private static Point3d GetProfileCenter(BSplineCurve[] curves)
    {
        var bounds = new Bounds3d(curves[0].ControlPoints[0]);
        foreach (var curve in curves)
            bounds = bounds.Union(GetSweepControlBounds(curve));
        return bounds.Min.Midpoint(bounds.Max);
    }

    private static Bounds3d GetSweepControlBounds(BSplineCurve curve)
    {
        var bounds = new Bounds3d(curve.ControlPoints[0]);
        foreach (var point in curve.ControlPoints[1..])
            bounds = bounds.Include(point);
        return bounds;
    }

    private static Frame3d RotateProfileToX(Vector3d normal)
    {
        var x = new Vector3d(1, 0, 0);
        var cross = normal.Cross(x);
        var dot = normal.Dot(x);
        return cross.TryNormalizeDirection(out var axis) ? Frame3d.Identity.Rotate(axis, Math.Atan2(cross.Length, dot)) :
            dot < 0 ? MakeFrame(default, x.Scale(-1), new(0, 1, 0)) : Frame3d.Identity;
    }

    private static Vector3d PreferredSweepYAxis(Vector3d tangent) =>
        Math.Abs(tangent.Z) > Math.Max(Math.Abs(tangent.X), Math.Abs(tangent.Y)) ? new(0, 1, 0) : new(-tangent.Y, tangent.X, 0);

    private static Frame3d PathFrame(Point3d point, Vector3d tangent, Vector3d normal) =>
        MakeFrame(point, tangent, normal.Cross(tangent));

    private readonly record struct PathSweepSpan(BSplineCurve Curve, Point3d Start, Point3d End, Vector3d Entering,
        Vector3d Leaving, bool IsLine, Circle3d? Circle, double SweepDegrees);
    private readonly record struct PathSweepJoint(Point3d Point, Vector3d Normal, Vector3d? Incoming = null, double Angle = 0);
    private sealed record PathSweepStation(Point3d Point, BrepVertexId[] Vertices, BSplineCurve[] Curves, BrepEdgeId[] Edges);
}
