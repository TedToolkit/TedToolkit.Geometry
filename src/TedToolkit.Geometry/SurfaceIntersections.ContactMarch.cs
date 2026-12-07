// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts march and solve_node in intersect/surface_intersector/tangent_tracer.rs.

namespace TedToolkit.Geometry;

/// <summary>Describes why a local contact trace stopped.</summary>
public enum SplineContactTraceEnd
{
    /// <summary>No continuation could be resolved at the allowed scale.</summary>
    Unresolved,
    /// <summary>The trace reached or was directed out of the working rectangle.</summary>
    Boundary,
    /// <summary>The trace closed onto its original paired witness.</summary>
    Closed,
    /// <summary>No outgoing direction at a junction was sufficiently aligned with the arrival direction.</summary>
    Junction,
    /// <summary>The bounded march consumed its work allowance.</summary>
    WorkLimit,
    /// <summary>The trace reached the boundary of an established common surface region.</summary>
    CoincidentBoundary,
}

/// <summary>The samples of a directed contact trace and the way it ended.</summary>
/// <param name="End">The reason the trace stopped.</param>
/// <param name="Samples">The ordered paired witnesses, including the initial point and the repeated closure when closed.</param>
/// <param name="Junctions">Newly refined crossing junctions encountered by this trace.</param>
public readonly record struct SplineContactTrace(SplineContactTraceEnd End, ReadOnlyMemory<SplineTangentContact> Samples,
    ReadOnlyMemory<SplineTangentContact> Junctions);

public static partial class SurfaceIntersections
{
    /// <summary>Traces a surface contact in one direction through adaptive model-space steps.</summary>
    /// <param name="first">The first spline surface.</param>
    /// <param name="firstDomain">Its bounded working rectangle.</param>
    /// <param name="second">The second spline surface.</param>
    /// <param name="secondDomain">Its bounded working rectangle.</param>
    /// <param name="firstParameters">The initial UV witness on the first surface.</param>
    /// <param name="secondParameters">The initial UV witness on the second surface.</param>
    /// <param name="direction">A nonzero finite outgoing model-space direction.</param>
    /// <param name="mode">Whether to trace parallel normals or continue across crossing junctions.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <param name="knownJunctions">Optional model-space positions of known nodes in crossing mode.</param>
    /// <param name="cancellationToken">Cancels the march and its local solves.</param>
    /// <returns>The directed trace. A partial trace includes the witnesses resolved before its stop.</returns>
    /// <exception cref="ArgumentNullException">Either spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, parameter, direction, mode, tolerance, or junction is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineContactTrace TraceSplineContact(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, Point2d firstParameters, Point2d secondParameters,
        Vector3d direction, SplineContactTraceMode mode, double tolerance = 1e-6, ReadOnlySpan<Point3d> knownJunctions = default,
        CancellationToken cancellationToken = default)
    {
        if (!direction.TryNormalizeDirection(out var tangent))
            throw new ArgumentOutOfRangeException(nameof(direction));
        foreach (var junction in knownJunctions)
            if (!junction.IsFinite)
                throw new ArgumentOutOfRangeException(nameof(knownJunctions));
        var search = CreateContactSearch(first, firstDomain, second, secondDomain, firstParameters, secondParameters, mode, tolerance, cancellationToken);
        if (!search.TryRead(new(firstParameters, secondParameters), out var start) || start.Gap.Length > tolerance / 10)
            return default;
        var sign = GetNormalSign(start);
        if (mode == SplineContactTraceMode.Tangent && start.NormalGap(sign).Length > TangentNormalLimit)
            return default;
        return search.March(start, tangent, mode, sign, knownJunctions);
    }

    private sealed partial class SplineContactSearch
    {
        public SplineContactTrace March(ContactStation start, Vector3d direction, SplineContactTraceMode mode, double sign,
            ReadOnlySpan<Point3d> knownJunctions)
        {
            var initialStep = .002 * Size;
            if (!(initialStep > 0 && double.IsFinite(initialStep)))
                return default;
            var maximumStep = .05 * Size;
            var minimumStep = Math.Max(1e-7 * Size, 10 * Tolerance);
            var points = new List<ContactStation> { start };
            var discovered = new List<SplineTangentContact>();
            var known = new List<Point3d>(knownJunctions.ToArray());
            var current = start;
            var tangent = direction;
            var length = initialStep;
            var totalLength = 0d;
            var nodePasses = 0;
            var currentIsNode = ContactAngle(start) < Math.PI / 18000;
            var minimumAdvance = 1e-3 * Tolerance;
            var angleLimit = Math.Cos(Math.PI / 30);
            var growthLimit = Math.Cos(Math.PI / 120);
            if (InsideCoincidence(start.Site))
                return Finish(SplineContactTraceEnd.CoincidentBoundary);
            for (var iteration = 0; iteration < 20000 && points.Count <= 5000; iteration++)
            {
                Cancellation.ThrowIfCancellationRequested();
                var status = Step(current, tangent, length, mode, sign, out var next);
                if (status == SplineContactStepStatus.HeadingOut)
                    return Finish(SplineContactTraceEnd.Boundary);
                if (status == SplineContactStepStatus.Unresolved)
                {
                    length /= 2;
                    if (length < minimumStep)
                        return Finish(SplineContactTraceEnd.Unresolved);
                    continue;
                }

                var coincidence = ReadCoincidenceEntry(current, next, mode, sign, out var cut);
                if (coincidence == CoincidenceStep.Boundary)
                {
                    if (cut.Point.OffsetFrom(current.Point).Length > minimumAdvance)
                        points.Add(cut);
                    return Finish(SplineContactTraceEnd.CoincidentBoundary);
                }
                if (coincidence == CoincidenceStep.Unresolved)
                {
                    length /= 2;
                    if (length < minimumStep)
                        return Finish(SplineContactTraceEnd.Unresolved);
                    continue;
                }

                var chord = next.Point.OffsetFrom(current.Point);
                if (!chord.TryGetLengthAndDirection(out var distance, out var unitChord) || distance < minimumAdvance)
                    return Finish(SplineContactTraceEnd.Unresolved);
                var guess = unitChord.Scale(2).Subtract(tangent);
                var normal = next.First.Normal;
                var continuation = guess.Subtract(normal.Scale(normal.Dot(guess)));
                _ = continuation.TryNormalizeDirection(out var nextDirection);
                var cosine = nextDirection.Dot(tangent);
                if (cosine < angleLimit && length > minimumStep)
                {
                    length /= 2;
                    continue;
                }

                if (mode == SplineContactTraceMode.Crossing)
                {
                    if (!TryFindMarchJunction(current, next, tangent, distance, currentIsNode, points, known, discovered, out var junction))
                        return Finish(SplineContactTraceEnd.Unresolved);
                    if (junction is { } atNode)
                    {
                        var arriving = tangent;
                        if (points.Count > 2 && atNode.Point.OffsetFrom(points[^2].Point).TryNormalizeDirection(out var incoming))
                            arriving = incoming;
                        if (atNode.Point.OffsetFrom(start.Point).Length < 100 * Tolerance && arriving.Dot(direction) > .5)
                        {
                            if (!CanCloseInChart(atNode, start))
                                return Finish(SplineContactTraceEnd.Junction);
                            points[^1] = start;
                            return Finish(SplineContactTraceEnd.Closed);
                        }
                        if (++nodePasses > 20)
                            return Finish(SplineContactTraceEnd.WorkLimit);
                        var probe = Probe(atNode, mode, sign);
                        var best = Math.Cos(Math.PI / 4);
                        var departure = default(Vector3d);
                        foreach (var candidate in probe.Directions.Span)
                        {
                            var score = candidate.Dot(arriving);
                            if (score > best)
                                (departure, best) = (candidate, score);
                        }
                        if (departure == default)
                            return Finish(SplineContactTraceEnd.Junction);
                        totalLength += atNode.Point.OffsetFrom(current.Point).Length;
                        (current, tangent, length, currentIsNode) = (atNode, departure, initialStep, true);
                        continue;
                    }
                }

                if (status == SplineContactStepStatus.Advanced && points.Count >= 4 && totalLength > 4 * length)
                {
                    var toStart = start.Point.OffsetFrom(current.Point);
                    if (toStart.Length < 1.5 * length && toStart.Dot(tangent) > .5 * toStart.Length && CanCloseInChart(current, start))
                    {
                        points.Add(start);
                        return Finish(SplineContactTraceEnd.Closed);
                    }
                }
                points.Add(next);
                totalLength += distance;
                if (status == SplineContactStepStatus.ReachedBoundary)
                    return Finish(SplineContactTraceEnd.Boundary);
                (current, tangent, currentIsNode) = (next, nextDirection, false);
                if (cosine > growthLimit)
                    length = Math.Min(1.5 * length, maximumStep);
            }
            return Finish(SplineContactTraceEnd.WorkLimit);

            SplineContactTrace Finish(SplineContactTraceEnd end) => new(end,
                points.Select(point => point.ToContact()).ToArray(), discovered.ToArray());
        }

        private bool TryFindMarchJunction(ContactStation current, ContactStation next, Vector3d tangent, double distance, bool currentIsNode,
            List<ContactStation> points, List<Point3d> known, List<SplineTangentContact> discovered, out ContactStation? junction)
        {
            junction = null;
            foreach (var point in known)
            {
                var delta = point.OffsetFrom(current.Point);
                var reach = delta.Length;
                if (reach < 10 * Tolerance || reach > 1.05 * distance + 10 * Tolerance || delta.Dot(tangent) <= .5 * reach)
                    continue;
                if (!SolveJunction(current, out var node) || node.Point.OffsetFrom(point).Length > 100 * Tolerance)
                    return false;
                points.Add(node);
                junction = node;
                return true;
            }
            if (currentIsNode || points.Count < 3)
                return true;
            var angle = ContactAngle(current);
            if (!(angle < ContactAngle(points[^2]) && angle <= ContactAngle(next) && angle < Math.PI / 60) ||
                !SolveJunction(current, out var found) || found.Point.OffsetFrom(current.Point).Length >= 2 * distance)
                return true;
            if (found.Point.OffsetFrom(current.Point).Dot(tangent) > 0)
                points.Add(found);
            else
                points[^1] = found;
            if (!known.Any(point => point.OffsetFrom(found.Point).Length < 100 * Tolerance))
            {
                known.Add(found.Point);
                discovered.Add(found.ToContact());
            }
            junction = found;
            return true;
        }

        private bool SolveJunction(ContactStation seed, out ContactStation joint) =>
            TryCorrect(seed.Site, new(SplineContactTraceMode.Tangent, GetNormalSign(seed)), out joint) && Meets(joint.Site);

        private static double ContactAngle(ContactStation station) =>
            Math.Asin(Math.Min(1, station.First.Normal.Cross(station.Second.Normal).Length));
    }
}
