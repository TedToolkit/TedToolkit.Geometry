// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts sweep_along_segments in sweep/segments.rs.

namespace TedToolkit.Geometry;

/// <summary>A swept boundary representation and the motions of its authored section at the path stations.</summary>
/// <param name="Body">The sewn B-rep.</param>
/// <param name="Placements">Rigid motions at the start, at half the path length, and at the end.</param>
public sealed record SegmentedSweepResult(Brep Body, SweepPathPlacements Placements);

public static partial class BrepPrimitives
{
    /// <summary>Sweeps the authored section along a certified tangent chain of lines and circular rotations.</summary>
    /// <param name="profile">Bounded segments, polylines, conics, or splines with finite positive weights.</param>
    /// <param name="segments">The directed line and rotation segments in traversal order.</param>
    /// <param name="capEnds">Whether to close both ends with planar caps and require a manifold solid.</param>
    /// <param name="modelTolerance">The positive finite distance for profile vertices and sewing.</param>
    /// <param name="gapTolerance">The finite nonnegative distance allowed at neighboring path endpoints.</param>
    /// <param name="turnTolerance">The finite nonnegative tolerance on one minus the tangent cosine.</param>
    /// <param name="minimumLength">The finite nonnegative lower limit for each line length or rotation radius.</param>
    /// <remarks>The section starts in its modeled world position. Every segment transports it rigidly and sweeps it
    /// by extrusion or revolution. Open sweeps keep the short section edges through sewing.</remarks>
    /// <exception cref="ArgumentException">The profile, join, or requested cap geometry is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The output has no faces, the requested solid does not close, or the geometry exceeds the finite range.</exception>
    public static SegmentedSweepResult CreateSegmentedSweep(ReadOnlySpan<ICurve3d> profile, ReadOnlySpan<SweepPathSegment> segments,
        bool capEnds = true, double modelTolerance = 1e-5, double gapTolerance = 1e-9,
        double turnTolerance = 1e-12, double minimumLength = 1e-12)
    {
        if (!(modelTolerance > 0 && double.IsFinite(1000 * modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        if (profile.IsEmpty)
            throw new ArgumentException("Supply at least one section curve.", nameof(profile));
        var placements = SweepPathQueries.CreatePlacements(segments, gapTolerance, turnTolerance, minimumLength);
        var section = ReadSweepProfile(profile, modelTolerance);
        var omittedCorners = !capEnds && IsClosedLinearSweepSection(profile) ? new List<SweepCornerChordAuthority>() : null;

        var parts = new Brep[segments.Length + (capEnds ? 2 : 0)];
        var at = Transform3d.Identity;
        for (var i = 0; i < segments.Length; i++)
        {
            var placed = CarrySection(at);
            var segment = segments[i];
            if (segment.Line is { } line)
            {
                var step = line.End.OffsetFrom(line.Start);
                parts[i] = CreateLinearSweep(placed, step, step.Length, capEnds: false, tolerance: modelTolerance);
            }
            else if (segment.Rotation is { } turn)
            {
                var degrees = Math.Min(360, double.RadiansToDegrees(turn.AngleRadians));
                parts[i] = CreateRotationalSweep(placed, turn.Center, turn.Axis, degrees, capEnds: false, tolerance: modelTolerance);
                if (omittedCorners is not null && degrees < FullSweepThreshold &&
                    TryReadOmittedSweepCorner(placed, parts[i], turn, modelTolerance) is { } corner)
                    omittedCorners.Add(corner);
            }
            else
                throw new ArgumentException("Every segment needs a line or a rotation.", nameof(segments));
            if (parts[i].Faces.IsEmpty)
                throw new ArithmeticException("A swept segment produced no wall faces.");
            at = SweepPathQueries.Carry(segment, at, 1);
        }

        if (capEnds)
        {
            parts[^2] = CreateCap(section);
            parts[^1] = CreateCap(CarrySection(placements.End));
        }
        var stitchTolerance = 2 * Math.Min(modelTolerance, .0005);
        var sewn = BrepStitcher.StitchAdvanced(parts, stitchTolerance, new(SplitEdgesAtVertices: false));
        if (capEnds && sewn.RemainingLaminaEdgeCount != 0)
            sewn = BrepStitcher.StitchAdvanced(sewn.Body, 20 * stitchTolerance, new(SplitEdgesAtVertices: false));
        var body = BrepStitcher.OrientTrimmedSurfaces(sewn.Body, unifyOnly: !capEnds && sewn.RemainingLaminaEdgeCount != 0,
            modelTolerance: modelTolerance).Body;
        if (body.Faces.IsEmpty || capEnds && !body.IsManifoldSolid)
            throw new ArithmeticException("The swept walls and caps did not form the requested body.");
        body = body.WithCertifiedSweepSupports();
        var hasSewnGap = sewn.MaximumVertexGap > 0;
        var tightenBodyTolerance = modelTolerance < body.Tolerance;
        if (!capEnds && (hasSewnGap || tightenBodyTolerance) && sewn.StitchedEdgeCount > 0 &&
            sewn.RemainingLaminaEdgeCount == 0 && body.IsManifoldSolid)
        {
            SweepCornerChordAuthority[] corners = omittedCorners is { Count: > 0 } &&
                SweepPathQueries.HasClosedSegmentJoins(segments, Math.Min(modelTolerance, Math.Min(gapTolerance, 1e-9)),
                    Math.Min(turnTolerance, 1e-12), minimumLength)
                ? omittedCorners.ToArray() : [];
            if (tightenBodyTolerance)
            {
                // Sewing can retain the input body's ambient tolerance. Validate the
                // closed walls and any endpoint coverage under the requested tolerance.
                var tightened = body.WithTolerance(modelTolerance);
                var covered = hasSewnGap ? tightened.WithCoveredSweepSewingVertexGaps(modelTolerance, corners) : tightened;
                // Endpoint coverage publishes a new snapshot only after a full check.
                if (!ReferenceEquals(covered, tightened) || IsValidClosedSweep(tightened))
                    return new(covered, placements);
            }
            if (hasSewnGap)
                body = body.WithCoveredSweepSewingVertexGaps(modelTolerance, corners);
        }
        return new(body, placements);

        BSplineCurve[] CarrySection(Transform3d motion) => motion == Transform3d.Identity ? section :
            Array.ConvertAll(section, curve => MapProfile(curve, motion.Transform));

        Brep CreateCap(BSplineCurve[] curves)
        {
            var cap = CreateLinearSweep(curves, default, 0, capEnds: true, tolerance: modelTolerance);
            return cap.Faces.IsEmpty ? throw new ArgumentException("Capping needs closed planar section loops.", nameof(profile)) : cap;
        }
    }

    private static bool IsClosedLinearSweepSection(ReadOnlySpan<ICurve3d> profile)
    {
        if (profile.Length < 3)
            return false;
        for (var i = 0; i < profile.Length; i++)
            if (profile[i] is not LineSegment3d current ||
                profile[(i + 1) % profile.Length] is not LineSegment3d next || current.End != next.Start)
                return false;
        return true;
    }

    private static SweepCornerChordAuthority? TryReadOmittedSweepCorner(ReadOnlySpan<BSplineCurve> section,
        Brep wall, SweepPathRotation turn, double modelTolerance)
    {
        // One linear generator has to be absent from this actual partial revolve.
        if (wall.Faces.Length != section.Length - 1 || !TryGetCornerUnit(new(turn.Axis), out var axis))
            return null;
        var center = new RoundedVector3d(turn.Center);
        var featureSize = (new RoundedVector3d(turn.Start) - center).ScaledLength();
        // For admission use the smaller size bin when the enclosed size straddles a boundary.
        if (!featureSize.IsFinite || featureSize.High > 5e6 || !TryGetCornerBand(featureSize.Low, out var band))
            return null;

        var snapReach = Math.Min(band.Low, modelTolerance);
        var pointRoundoff = ((RoundedInterval)featureSize.Low).TightMultiply(CertifiedGeometry.Gamma(512)).Low;
        (RoundedVector3d Start, RoundedVector3d End)? omitted = null;
        foreach (var curve in section)
        {
            if (curve.Degree != 1 || curve.ControlPoints.Length != 2 || !curve.Weights.IsEmpty)
                return null;
            var start = new RoundedVector3d(curve.ControlPoints[0]) - center;
            var end = new RoundedVector3d(curve.ControlPoints[1]) - center;
            if (!(start.Cross(axis).ScaledLength().High < snapReach && end.Cross(axis).ScaledLength().High < snapReach))
                continue;
            if (omitted is not null)
                return null;
            omitted = (start, end);
        }
        if (omitted is not { } generator)
            return null;
        var height = (generator.End - generator.Start).Dot(axis);
        if (!(height.Low > pointRoundoff || height.High < -pointRoundoff))
            return null;

        var (sine, cosine) = EncloseCornerTurn(turn.AngleRadians);
        var chordFactor = EncloseCornerTurn(turn.AngleRadians * .5).Sine.TightMultiply(2);
        if (!chordFactor.IsFinite || !(chordFactor.Low > 0))
            return null;

        var first = MakeStation(generator.Start);
        var last = MakeStation(generator.End);
        return HasProjectedVertex(first.OnAxis) && HasProjectedVertex(last.OnAxis)
            ? new(center, axis, first, last, band.Low, chordFactor, pointRoundoff) : null;

        SweepCornerChordStation MakeStation(RoundedVector3d point)
        {
            var onAxis = axis * point.Dot(axis);
            var spun = point * cosine + axis.Cross(point) * sine + onAxis * ((RoundedInterval)1 - cosine);
            return new(point, spun, onAxis);
        }

        bool HasProjectedVertex(RoundedVector3d point)
        {
            foreach (var vertex in wall.Vertices)
                if (((new RoundedVector3d(vertex.Point) - center) - point).ScaledLength().High <= pointRoundoff)
                    return true;
            return false;
        }
    }

    private static BSplineCurve[] ReadSweepProfile(ReadOnlySpan<ICurve3d> profile, double tolerance, string parameterName = "profile")
    {
        var curves = new BSplineCurve[profile.Length];
        for (var i = 0; i < curves.Length; i++)
            curves[i] = ReadSweepSpline(profile[i], tolerance, parameterName);
        return curves;
    }

    internal static BSplineCurve ReadSweepSpline(ICurve3d curve, double tolerance, string parameterName)
    {
        if (curve is not (LineSegment3d or Polyline3d or Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or BSplineCurve or HomogeneousBSplineCurve))
            throw new ArgumentException("A sweep curve needs an exact finite spline representation.", parameterName);
        if (curve is HomogeneousBSplineCurve homogeneous)
        {
            foreach (var control in homogeneous.ControlPoints)
                if (!(control.Weight > 0))
                    throw new ArgumentException("Sweep control weights must be positive.", parameterName);
            if (!homogeneous.TryToBSplineCurve(out var cartesian))
                throw new ArgumentException("The sweep curve cannot be converted to a finite spline.", parameterName);
            curve = cartesian;
        }
        return BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), tolerance);
    }
}
