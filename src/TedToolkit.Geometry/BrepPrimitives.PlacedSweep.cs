// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts sweep_placed in solidcore-ops/src/sweep.rs.

namespace TedToolkit.Geometry;

/// <summary>How a placed sweep carries its section orientation.</summary>
public enum SweepTransport
{
    /// <summary>Turn the section with the path.</summary>
    Follow,
    /// <summary>Keep the section's orientation fixed.</summary>
    Translate,
    /// <summary>Orient the section using a fixed up direction.</summary>
    Upright,
}

/// <summary>The construction selected for a placed sweep.</summary>
public enum SweepRoute
{
    /// <summary>One extrusion along the certified chord.</summary>
    Straight,
    /// <summary>One revolution about the certified common axis.</summary>
    Circular,
    /// <summary>Exact walls for the certified tangent chain of lines and turns.</summary>
    Segmented,
    /// <summary>A spline sweep of the joined trajectory.</summary>
    Curve,
}

/// <summary>A path comparison that prevented sweep construction.</summary>
public sealed class SweepPathException : ArgumentException
{
    internal SweepPathException(string message, int pieceIndex, SweepPathCheck check, ToleranceVerdict verdict)
        : base(message, "path") => (PieceIndex, Check, Verdict) = (pieceIndex, check, verdict);

    /// <summary>The zero-based piece index, or the preceding piece for a gap between two pieces.</summary>
    public int PieceIndex { get; }

    /// <summary>The comparison that prevented construction.</summary>
    public SweepPathCheck Check { get; }

    /// <summary>The outcome of the selected comparison.</summary>
    public ToleranceVerdict Verdict { get; }
}

/// <summary>A placed sweep's body, three station motions, and selected construction.</summary>
public sealed record PlacedSweepResult(Brep Body, SweepPathPlacements Placements, SweepRoute Route);

public static partial class BrepPrimitives
{
    /// <summary>Sweeps a section in its authored position using the route certified for its directed path.</summary>
    /// <param name="profile">Bounded spatial section curves in world coordinates.</param>
    /// <param name="path">Bounded path pieces in traversal order.</param>
    /// <param name="transport">How a section's orientation follows a curved path.</param>
    /// <param name="capEnds">Whether to require a solid and cap the ends of an open sweep.</param>
    /// <param name="upDirection">The finite direction used for upright transport.</param>
    /// <param name="modelTolerance">The positive finite tolerance for constructing and sewing faces.</param>
    /// <returns>The body with its station motions and route.</returns>
    /// <remarks>The curve route joins forward runs of polynomial line pieces into single spans when their positions
    /// and directions agree over the run within the smaller of the construction and default B-rep tolerances.</remarks>
    /// <exception cref="ArgumentException">A curve list, transport, or section cannot be used for the sweep.</exception>
    /// <exception cref="SweepSectionPastCornerException">A linear section is proved to extend past a corner of a tangent Follow path.</exception>
    /// <exception cref="SweepPathException">An exact follow route is undecided, or a fallback path has an unproved joint or closure.</exception>
    /// <exception cref="NotSupportedException">An upright path runs within the frame tolerance of its up direction.</exception>
    /// <exception cref="ArithmeticException">The body cannot be constructed or does not have the requested topology.</exception>
    public static PlacedSweepResult CreatePlacedSweep(ReadOnlySpan<ICurve3d> profile, ReadOnlySpan<ICurve3d> path,
        SweepTransport transport = SweepTransport.Follow, bool capEnds = true, Vector3d? upDirection = null, double modelTolerance = 1e-5)
    {
        const double pathGap = 1e-9;
        const double openGap = 1e-6;
        if (!(modelTolerance > 0 && double.IsFinite(1000 * modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        if (transport is not (SweepTransport.Follow or SweepTransport.Translate or SweepTransport.Upright))
            throw new ArgumentOutOfRangeException(nameof(transport));
        if (transport == SweepTransport.Upright && upDirection is not { IsFinite: true })
            throw new ArgumentException("An upright sweep needs a finite up direction.", nameof(upDirection));
        if (profile.IsEmpty || path.IsEmpty)
            throw new ArgumentException("Supply at least one section curve and one path curve.");
        foreach (var curve in path)
        {
            ArgumentNullException.ThrowIfNull(curve);
            if (curve is LineSegment3d line && CertifiedGeometry.Distance(line.Start, line.End).Above(pathGap) != ToleranceVerdict.Yes)
                throw new ArgumentException("A sweep path line needs endpoints proved apart by more than 1e-9.", nameof(path));
        }

        SweepPathDoubt? doubt = null;
        if (ReadPathPieces<LineSegment3d>(path) is { } lines)
        {
            var straight = SweepPathQueries.ClassifyStraight(lines);
            if (straight.Geometry is { } chord)
            {
                var step = chord.End.OffsetFrom(chord.Start);
                var body = CreateLinearSweep(ReadSweepProfile(profile, modelTolerance), step, step.Length,
                    capEnds: capEnds, tolerance: modelTolerance);
                return Finish(body, new(Transform3d.Identity, Transform3d.Identity.Translate(step.Scale(.5)),
                    Transform3d.Identity.Translate(step)), SweepRoute.Straight, capEnds);
            }
            doubt = straight.Doubt;
        }

        if (transport == SweepTransport.Follow)
        {
            if (ReadPathPieces<CircularArc3d>(path) is { } arcs)
            {
                var circular = SweepPathQueries.ClassifyCircular(arcs);
                if (circular.Geometry is { } ring)
                {
                    var angle = Math.Min(Math.Tau, ring.AngleRadians);
                    var body = CreateRotationalSweep(ReadSweepProfile(profile, modelTolerance), ring.Center, ring.Axis,
                        Math.Min(360, double.RadiansToDegrees(angle)), capEnds: capEnds, tolerance: modelTolerance);
                    return Finish(body, new(Transform3d.Identity, Transform3d.Identity.Rotate(ring.Center, ring.Axis, .5 * angle),
                        Transform3d.Identity.Rotate(ring.Center, ring.Axis, angle)), SweepRoute.Circular, capEnds, ring.Axis);
                }
                doubt ??= circular.Doubt;
            }
            var segmented = SweepPathQueries.ClassifySegmented(path);
            if (segmented.Geometry is { } segments)
            {
                CheckPlacedSweepCornerClearance(profile, segments.AsSpan());
                var swept = CreateSegmentedSweep(profile, segments.AsSpan(), capEnds, modelTolerance);
                return new(swept.Body, swept.Placements, SweepRoute.Segmented);
            }
            doubt ??= segmented.Doubt;
            if (doubt is { } uncertain)
                throw new SweepPathException("An exact sweep route is undecided at the path tolerance.",
                    uncertain.PieceIndex, uncertain.Check, ToleranceVerdict.Undecided);
        }

        for (var i = 0; i < path.Length - 1; i++)
        {
            var relation = SweepPathQueries.CompareEndToStart(path[i], path[i + 1], pathGap);
            if (relation != ToleranceVerdict.Yes)
                throw new SweepPathException("Neighboring path pieces do not have a proved join.", i, SweepPathCheck.Gap, relation);
        }
        var closed = SweepPathQueries.CompareEndToStart(path[^1], path[0], pathGap) == ToleranceVerdict.Yes;
        if (!closed && SweepPathQueries.CompareEndToStart(path[^1], path[0], openGap) is var ends && ends != ToleranceVerdict.No)
            throw new SweepPathException("The path's terminal points are neither proved coincident nor sufficiently apart.",
                path.Length - 1, SweepPathCheck.Open, ends);

        var closedSegments = closed && transport == SweepTransport.Follow ? SweepPathQueries.ReadClosedSegmented(path) : default;
        if (!closedSegments.IsDefault)
            CheckPlacedSweepCornerClearance(profile, closedSegments.AsSpan());

        var proofTolerance = Math.Min(pathGap, modelTolerance);
        if (capEnds && !closedSegments.IsDefault)
        {
            if (ReadClosedSweepSection(profile, path, closedSegments.AsSpan(), modelTolerance, proofTolerance) is { } linearSection)
                return CreateClosedFollowSweep(profile, path, linearSection, closedSegments.AsSpan(), modelTolerance, proofTolerance);
            if (ReadClosedNestedSweepSection(profile, path, closedSegments.AsSpan(), modelTolerance, proofTolerance) is { } nestedSection)
                return CreateClosedFollowSweep(profile, path, nestedSection.Splines, closedSegments.AsSpan(), modelTolerance,
                    proofTolerance, nestedSection);
        }

        var trajectory = JoinPlacedSweepPath(path, modelTolerance);
        var section = ReadSweepProfile(profile, modelTolerance);
        var options = new CurveSweepOptions(CapEnds: capEnds && !closed, TranslateProfile: transport == SweepTransport.Translate,
            Tolerance: modelTolerance) { ProfileAtPathStart = true };
        if (transport != SweepTransport.Translate)
        {
            Vector3d? unitUp = null;
            if (transport == SweepTransport.Upright)
            {
                if (upDirection is not { } up || !up.TryNormalizeDirection(out var unit))
                    throw new ArgumentException("A curved upright sweep needs a nonzero up direction.", nameof(upDirection));
                unitUp = unit;
            }
            Span<Transform3d> stations = stackalloc Transform3d[3];
            var transported = CreateCurveSweepCore(section, trajectory, options, scale: null, stations, unitUp, closed);
            return Finish(transported.Body, new(stations[0], stations[1], stations[2]), SweepRoute.Curve, capEnds);
        }

        var start = trajectory.Evaluate(trajectory.DomainStart);
        var middle = trajectory.Evaluate(double.Lerp(trajectory.DomainStart, trajectory.DomainEnd, .5));
        var end = trajectory.Evaluate(trajectory.DomainEnd);
        var translated = CreateCurveSweepCore(section, trajectory, options, scale: null, closedPath: closed);
        return Finish(translated.Body, new(Transform3d.Identity, Transform3d.Identity.Translate(middle.OffsetFrom(start)),
            Transform3d.Identity.Translate(end.OffsetFrom(start))), SweepRoute.Curve, capEnds);
    }

    private static BSplineCurve[]? ReadClosedSweepSection(ReadOnlySpan<ICurve3d> profile, ReadOnlySpan<ICurve3d> path,
        ReadOnlySpan<SweepPathSegment> segments, double modelTolerance, double proofTolerance)
    {
        if (profile.Length < 3)
            return null;
        for (var i = 0; i < profile.Length; i++)
            if (profile[i] is not LineSegment3d line || profile[(i + 1) % profile.Length] is not LineSegment3d next ||
                line.End != next.Start ||
                CertifiedGeometry.Distance(line.Start, line.End).Above(proofTolerance) != ToleranceVerdict.Yes)
                return null;

        try
        {
            var leaving = segments[0].Line is { } firstLine ? firstLine.End.OffsetFrom(firstLine.Start) :
                segments[0].Rotation is { } firstTurn ? firstTurn.Axis.Cross(firstTurn.Start.OffsetFrom(firstTurn.Center)) : default;
            if (!CurvePlanarity.TryGetPlane(path, proofTolerance, out _) ||
                !CurvePlanarity.TryGetPlane(profile, proofTolerance, out _) ||
                CurvePlanarity.CompareProfilePerpendicular(profile, leaving) != ToleranceVerdict.Yes)
                return null;

            var section = ReadSweepProfile(profile, modelTolerance);
            // Combined safety checks on one directed, planar boundary. Nested sections
            // require their own independently sewn walls and material subtraction.
            return CurveLoops.TryOrder(section, out var ordering, proofTolerance) && ordering.CurveCounts.Length == 1 &&
                CurveLoops.TryGroupPlanarRegions(section, ordering, out _, proofTolerance) ? section : null;
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error))
        {
            return null;
        }
    }

    private static PlacedSweepResult CreateClosedFollowSweep(ReadOnlySpan<ICurve3d> profile, ReadOnlySpan<ICurve3d> path,
        BSplineCurve[] section, ReadOnlySpan<SweepPathSegment> segments, double modelTolerance, double proofTolerance,
        ClosedNestedSweepSection? nestedSection = null)
    {
        Span<Transform3d> stations = stackalloc Transform3d[3];
        PlacedSweepResult fitted;
        try
        {
            var trajectory = JoinPlacedSweepPath(path, modelTolerance);
            var options = new CurveSweepOptions(CapEnds: false, Tolerance: modelTolerance) { ProfileAtPathStart = true };
            var transported = CreateCurveSweepCore(section, trajectory, options, scale: null, stations, closedPath: true);
            fitted = Finish(transported.Body, new(stations[0], stations[1], stations[2]), SweepRoute.Curve, capEnds: true);
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error))
        {
            if (TryRecoverClosedFollowSweep(profile, segments, modelTolerance, proofTolerance, nestedSection) is { } recovered)
                return recovered;
            throw;
        }

        if (IsValidClosedSweep(fitted.Body))
            return fitted;
        return TryRecoverClosedFollowSweep(profile, segments, modelTolerance, proofTolerance, nestedSection) ?? fitted;
    }

    private static BSplineCurve JoinPlacedSweepPath(ReadOnlySpan<ICurve3d> path, double modelTolerance)
    {
        var curves = new BSplineCurve[path.Length];
        for (var i = 0; i < curves.Length; i++)
            curves[i] = ReadSweepSpline(path[i], modelTolerance, nameof(path));
        if (curves.Length == 1)
            return curves[0];

        var pieces = CollapsePlacedSweepPathLines(curves, Math.Min(modelTolerance, Brep.DefaultTolerance));
        if (pieces.Length == 1)
            return pieces[0];
        return BSplineCurve.Join(Array.ConvertAll(pieces, curve => new BSplineJoinSegment(curve))) ??
            throw new ArgumentException("The sweep trajectory cannot be represented as a joined spline.", nameof(path));
    }

    // SolidCore #24492. One span for a forward collinear run keeps an uneven split from
    // introducing a change of wall parameter speed at an otherwise smooth joint.
    internal static BSplineCurve[] CollapsePlacedSweepPathLines(ReadOnlySpan<BSplineCurve> path, double tolerance)
    {
        if (!double.IsFinite(tolerance))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var lines = new LineSegment3d?[path.Length];
        for (var i = 0; i < lines.Length; i++)
        {
            var curve = path[i];
            if (curve.Degree == 1 && curve.Weights.IsEmpty && curve.ControlPoints is [var start, var end])
                lines[i] = new(start, end);
        }

        var pieces = new List<BSplineCurve>(path.Length);
        for (var start = 0; start < path.Length;)
        {
            var end = start + 1;
            if (lines[start] is { } first)
            {
                var last = first.End;
                while (end < lines.Length && lines[end] is { } next &&
                    next.Start.OffsetFrom(last).Length <= tolerance &&
                    PlacedSweepPathRunFollowsChord(lines.AsSpan(start, end - start + 1), first.Start, next.End, tolerance))
                {
                    last = next.End;
                    end++;
                }
                pieces.Add(end == start + 1 ? path[start] : new LineSegment3d(first.Start, last).ToBSplineCurve());
            }
            else
                pieces.Add(path[start]);
            start = end;
        }
        return pieces.ToArray();
    }

    private static bool PlacedSweepPathRunFollowsChord(ReadOnlySpan<LineSegment3d?> lines, Point3d start, Point3d end,
        double tolerance)
    {
        var chord = end.OffsetFrom(start);
        var lengthSquared = chord.LengthSquared;
        if (!(lengthSquared > 0 && double.IsFinite(lengthSquared)))
            return false;

        for (var i = 0; i < lines.Length; i++)
        {
            var line = lines[i]!.Value;
            if ((i != 0 && !InteriorToChord(line.Start)) || (i + 1 != lines.Length && !InteriorToChord(line.End)))
                return false;

            // Carry each leg's direction over the whole chord. A short angled leg can have
            // both endpoints near the chord and still send the transported section off course.
            var leg = line.End.OffsetFrom(line.Start);
            var across = leg.Cross(chord).Length;
            if (!double.IsFinite(across) || !(across <= tolerance * leg.Length))
                return false;
        }
        return true;

        bool InteriorToChord(Point3d point)
        {
            var offset = point.OffsetFrom(start);
            var along = offset.Dot(chord);
            return along > 0 && along < lengthSquared &&
                offset.Subtract(chord.Scale(along / lengthSquared)).Length <= tolerance;
        }
    }

    private static PlacedSweepResult? TryClosedSweepWalls(ReadOnlySpan<ICurve3d> profile, ReadOnlySpan<SweepPathSegment> segments,
        double modelTolerance, double proofTolerance)
    {
        try
        {
            var exact = CreateSegmentedSweep(profile, segments, capEnds: false, modelTolerance: modelTolerance);
            // On each authored line the closure displacement is affine. Bound its vertex
            // values directly with the end map minus identity, before rounding each point.
            var end = exact.Placements.End;
            var offset = new RoundedVector3d(end.Origin);
            var x = new RoundedVector3d(end.XAxis) - new RoundedVector3d(new Vector3d(1, 0, 0));
            var y = new RoundedVector3d(end.YAxis) - new RoundedVector3d(new Vector3d(0, 1, 0));
            var z = new RoundedVector3d(end.ZAxis) - new RoundedVector3d(new Vector3d(0, 0, 1));
            foreach (var curve in profile)
            {
                var point = ((LineSegment3d)curve).Start;
                var displacement = (offset + x * point.X + y * point.Y + z * point.Z).ScaledLength();
                if (!displacement.IsFinite || displacement.High > proofTolerance)
                    return null;
            }
            if (exact.Body.IsManifoldSolid && IsValidClosedSweep(exact.Body))
                return new(exact.Body, exact.Placements, SweepRoute.Segmented);
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error))
        {
            return null;
        }
        return null;
    }

    private static bool IsValidClosedSweep(Brep body)
    {
        try
        {
            return body.CheckBrep(BrepValidationLevel.Full).IsValid;
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error))
        {
            return false;
        }
    }

    private static bool IsClosedSweepGeometryFailure(Exception error) =>
        error is ArgumentException or ArithmeticException or NotSupportedException;

    private static T[]? ReadPathPieces<T>(ReadOnlySpan<ICurve3d> path) where T : struct, ICurve3d
    {
        if (path[0] is not T)
            return null;
        var result = new T[path.Length];
        for (var i = 0; i < path.Length; i++)
        {
            if (path[i] is not T curve)
                return null;
            result[i] = curve;
        }
        return result;
    }

    private static PlacedSweepResult Finish(Brep body, SweepPathPlacements placements, SweepRoute route, bool capEnds,
        Vector3d? revolutionAxis = null) =>
        !body.Faces.IsEmpty && (!capEnds || body.IsManifoldSolid)
            ? new(route == SweepRoute.Curve ? body : body.WithCertifiedSweepSupports(revolutionAxis), placements, route)
            : throw new ArithmeticException("The sweep did not produce the requested body.");
}
