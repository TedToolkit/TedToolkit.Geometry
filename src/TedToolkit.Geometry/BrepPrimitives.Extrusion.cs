// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the directional extrude entry in solidcore/src/sweep/extrude.rs.

namespace TedToolkit.Geometry;

/// <summary>The signed draft and outside corner rule for a directional extrusion.</summary>
/// <param name="AngleDegrees">The angle in degrees, strictly between −90 and 90. Positive angles taper inward.</param>
/// <param name="Corner">How the draft walls meet. Use tangent extensions, circular fillets, chamfers, or continuation along the wall supports.</param>
public readonly record struct ExtrusionDraft(double AngleDegrees, CurveOffsetCorner Corner = CurveOffsetCorner.LinearExtension);

public static partial class BrepPrimitives
{
    /// <summary>Extrudes an ordered profile a positive distance in a given direction, with optional draft.</summary>
    /// <param name="profile">The bounded spline or conic profile curves in traversal order. Draft requires one closed loop.</param>
    /// <param name="direction">The finite nonzero extrusion direction. Its magnitude does not affect the displacement.</param>
    /// <param name="distance">The finite positive displacement along the direction.</param>
    /// <param name="draft">The draft angle and corner rule, or null for a straight extrusion.</param>
    /// <param name="capEnds">Whether to cap ends supported by the profile.</param>
    /// <param name="modelTolerance">The finite positive tolerance for constructing and joining the swept faces.</param>
    /// <param name="loopGapTolerance">The finite nonnegative endpoint gap allowed for a drafted loop.</param>
    /// <param name="perpendicularTolerance">The finite nonnegative perpendicularity tolerance as a ratio of profile size.</param>
    /// <returns>The resulting B-rep.</returns>
    /// <remarks>A capped circle that closes during axial inward draft ends at the first apex. A nearly complete
    /// circular arc can use this construction when the omitted sector fits the model tolerance.</remarks>
    /// <exception cref="ArgumentException">The direction or profile is invalid, or the drafted profile fails a geometry check.</exception>
    /// <exception cref="ArgumentNullException">A profile curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The displacement, a tolerance, or a draft value is invalid.</exception>
    /// <exception cref="ExtrusionCornerException">The corner cannot close with the requested rule.</exception>
    /// <exception cref="NotSupportedException">Exact continuation needs a corner construction outside the supported profile forms.</exception>
    /// <exception cref="ArithmeticException">A sweep requires geometry outside the supported representation.</exception>
    public static Brep CreateExtrusion(ReadOnlySpan<ICurve3d> profile, Vector3d direction, double distance,
        ExtrusionDraft? draft = null, bool capEnds = true, double modelTolerance = 1e-5,
        double loopGapTolerance = 1e-6, double perpendicularTolerance = 1e-9)
    {
        if (!CertifiedGeometry.TryGetUnitDirection(direction, out var unit))
            throw new ArgumentException("A finite direction with usable length is required.", nameof(direction));
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        CertifiedGeometry.ValidateTolerance(loopGapTolerance);
        CertifiedGeometry.ValidateTolerance(perpendicularTolerance);
        if (profile.IsEmpty)
            throw new ArgumentException("The profile must contain at least one curve.", nameof(profile));

        if (draft.HasValue && SweepPathQueries.CompareClosedLoop(profile, loopGapTolerance) != ToleranceVerdict.Yes)
            throw new ArgumentException("The draft profile must be proved to be one closed loop.", nameof(profile));

        var splines = new BSplineCurve[profile.Length];
        for (var i = 0; i < profile.Length; i++)
        {
            var curve = profile[i];
            ArgumentNullException.ThrowIfNull(curve);
            var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (!domain.IsBounded || !(domain.Max > domain.Min))
                throw new ArgumentException("Every profile curve must have an increasing finite interval.", nameof(profile));
            splines[i] = curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d
                ? BrepCurveGeometry.ToBoundedSpline(curve, domain, modelTolerance)
                : BrepCurveGeometry.ReadExactAffineSpline(curve, domain) ??
                    throw new ArgumentException("A profile curve has no exact bounded spline representation.", nameof(profile));
        }

        if (draft is not { } taper)
            return CreateLinearSweepCore(splines, unit, distance, 1, capEnds, modelTolerance, labelWall: null,
                analyticWalls: capEnds && IsCardinalTriangularPrism(profile, unit));

        if (!(Math.Abs(taper.AngleDegrees) < 90) || !Enum.IsDefined(taper.Corner))
            throw new ArgumentOutOfRangeException(nameof(draft));
        if (CurvePlanarity.CompareProfilePerpendicular(splines, unit, perpendicularTolerance) != ToleranceVerdict.Yes)
            throw new ArgumentException("The draft profile must be proved perpendicular to the direction.", nameof(profile));
        if (capEnds && profile.Length == 1 &&
            TryCreateCappedDraftCircleAtApex(profile[0], unit, distance, taper, modelTolerance) is { } pointed)
            return pointed;
        var corner = taper.Corner;
        var polygon = corner is CurveOffsetCorner.LinearExtension or CurveOffsetCorner.CurveExtension or CurveOffsetCorner.Fillet
            ? ReadConcaveOrthogonalDraftLoop(splines)
            : null;
        if (polygon is not null && unit != polygon.Normal && unit != polygon.Normal.Scale(-1))
            polygon = null;
        var normal = polygon?.Normal ?? default;
        if (polygon is null && !CurvePlanarity.TryGetSweepProfileNormal(splines, out normal))
            throw new ArgumentException("The draft profile must have an oriented normal.", nameof(profile));
        var unitError = CertifiedGeometry.UnitComponentError;
        var alignment = CertifiedGeometry.DotUnitVectors(normal, unit, unitError, unitError);
        if (new BoundedScalar(Math.Abs(alignment.Value), alignment.ErrorBound).Above(.5) != ToleranceVerdict.Yes)
            throw new ArgumentException("The draft profile's normal must lie along the direction.", nameof(profile));

        // The taper's chart snaps a normal close to the Z axis and keeps its oriented side.
        var axis = Math.Abs(normal.Z) > .98 ? new Vector3d(0, 0, Math.Sign(normal.Z)) : normal;
        var height = Math.CopySign(distance, alignment.Value);
        if (corner is CurveOffsetCorner.LinearExtension or CurveOffsetCorner.CurveExtension)
        {
            var walls = SplitSweepCurves(splines, modelTolerance, normalizeParameters: false);
            if (HasSharpDraftCorner(walls, normal))
            {
                var draftWalls = TryCreatePlanarDraftWalls(walls, normal, axis, height, taper.AngleDegrees, capEnds, modelTolerance) ??
                    TryCreateCircularDraftWalls(profile, walls, normal, axis, height, taper, capEnds, modelTolerance);
                if (draftWalls is not null)
                    return draftWalls;
                if (corner == CurveOffsetCorner.CurveExtension)
                {
                    if (polygon is not null)
                        return CreateDraftSweepCore(splines, height, taper.AngleDegrees, CurveOffsetCorner.LinearExtension,
                            capEnds ? SweepEndCaps.Both : SweepEndCaps.None, axis, modelTolerance, requireProvedMiter: true);
                    foreach (var wall in walls)
                        if (!IsStraightDraftWall(wall, modelTolerance) && !wall.TryReadOffsetCircle(modelTolerance / 1000, out _, out _))
                            throw new ExtrusionCornerException(ExtrusionCornerRefusal.NotExact, wall.ControlPoints[0]);
                    throw new NotSupportedException("Exact continuation requires a supported arrangement of draft walls.");
                }
            }
            corner = CurveOffsetCorner.LinearExtension;
        }
        return CreateDraftSweep(splines, height, taper.AngleDegrees, corner,
            capEnds ? SweepEndCaps.Both : SweepEndCaps.None, axis, modelTolerance);
    }

    private static bool IsCardinalTriangularPrism(ReadOnlySpan<ICurve3d> profile, Vector3d normal)
    {
        if (profile is not [LineSegment3d a, LineSegment3d b, LineSegment3d c] ||
            a.End != b.Start || b.End != c.Start || c.End != a.Start)
            return false;
        var p = a.Start;
        var q = b.Start;
        var r = c.Start;
        var coplanar = normal switch
        {
            { X: 1 or -1, Y: 0, Z: 0 } => p.X == q.X && p.X == r.X,
            { X: 0, Y: 1 or -1, Z: 0 } => p.Y == q.Y && p.Y == r.Y,
            { X: 0, Y: 0, Z: 1 or -1 } => p.Z == q.Z && p.Z == r.Z,
            _ => false,
        };
        if (!coplanar)
            return false;
        var origin = new RoundedVector3d(p);
        var first = new RoundedVector3d(q) - origin;
        var second = new RoundedVector3d(r) - origin;
        var area = first.Cross(second).Dot(new RoundedVector3d(normal));
        return area.IsFinite && (area.Low > 0 || area.High < 0);
    }

    private static Brep? TryCreateCappedDraftCircleAtApex(ICurve3d profile, Vector3d direction, double distance,
        ExtrusionDraft draft, double tolerance)
    {
        var (circle, startAngle) = profile switch
        {
            Circle3d whole => (whole, 0d),
            CircularArc3d arc when arc.SweepAngle == Math.Tau || ProvesDraftCircleClosure(arc, tolerance) =>
                (arc.Circle, arc.StartAngleRadians),
            _ => default,
        };
        var frame = circle.Frame;
        if (!(circle.Radius > Math.Max(tolerance, SolidEffectiveZero) && draft.AngleDegrees > 0) ||
            draft.Corner is not (CurveOffsetCorner.LinearExtension or CurveOffsetCorner.CurveExtension or CurveOffsetCorner.Fillet) ||
            frame.CheckAxes() != FrameAxisIssues.None || !CertifiedGeometry.TryGetUnitDirection(frame.ZAxis, out var axis))
            return null;

        if (startAngle != 0)
        {
            // The native cone starts its seam at the authored beginning of a whole turn.
            var (sin, cos) = Math.SinCos(startAngle);
            var first = frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
            var second = frame.YAxis.Scale(cos).Subtract(frame.XAxis.Scale(sin));
            if (!Frame3d.TryReadOrthonormalAxes(frame.Origin, first, second, out frame) ||
                frame.CheckAxes() != FrameAxisIssues.None ||
                !CertifiedGeometry.TryGetUnitDirection(frame.ZAxis, out var clockAxis) || clockAxis != axis)
                return null;
        }

        // Reversing Y keeps the authored start ray while placing the cone along the requested axis.
        if (direction != axis && (direction != axis.Scale(-1) ||
            !Frame3d.TryReadOrthonormalAxes(frame.Origin, frame.XAxis, frame.YAxis.Scale(-1), out frame)))
            return null;

        var slope = Math.Tan(draft.AngleDegrees * (Math.PI / 180));
        var shrink = ((RoundedInterval)distance).TightMultiply(slope);
        if (!(slope > 0 && shrink.IsFinite && ((RoundedInterval)circle.Radius).TightSubtract(shrink).High <= tolerance))
            return null;

        // SolidCore taper_walls.rs::circle_closing_at_apex keeps the requested height only when
        // the circle is within the model tolerance of closing there. No far cap can remain.
        var apexHeight = Math.Min(distance, circle.Radius / slope);
        if (!(apexHeight > Math.Max(tolerance, SolidEffectiveZero) && double.IsFinite(apexHeight)))
            return null;
        return CreateCone(frame, circle.Radius, 0, apexHeight).WithTolerance(tolerance);
    }

    private static bool ProvesDraftCircleClosure(CircularArc3d arc, double tolerance)
    {
        var sweep = ((RoundedInterval)arc.EndAngleRadians).TightSubtract(arc.StartAngleRadians);
        var missing = RoundedInterval.Outward(Math.Tau, Math.Tau).TightSubtract(sweep);
        if (!(sweep.Low > Math.BitIncrement(Math.PI) && missing.Low > 0 && missing.High < Math.PI) ||
            !arc.TryEvaluateWithErrorBound(arc.StartAngleRadians, 0, out var start, out var startError) ||
            !arc.TryEvaluateWithErrorBound(arc.EndAngleRadians, 0, out var end, out var endError))
            return false;

        var evaluationError = ((RoundedInterval)startError).TightAdd(endError);
        var chord = CertifiedGeometry.Distance(start, end);
        var gap = ((RoundedInterval)chord.Value).TightAdd(chord.ErrorBound).TightAdd(evaluationError);
        if (!(gap.High <= tolerance))
            return false;

        var x = new RoundedVector3d(arc.Circle.Frame.XAxis);
        var y = new RoundedVector3d(arc.Circle.Frame.YAxis);
        var stretchSquared = ((RoundedInterval)Math.Max(x.LengthSquared().High, y.LengthSquared().High))
            .TightAdd(x.Dot(y).Magnitude).High;
        var stretch = Math.BitIncrement(Math.Sqrt(stretchSquared));
        // Each point of the added rim is at most half the missing arc length from one held end.
        // Sections of the cone shrink toward the apex, so the rim bounds the whole completion.
        var addedReach = missing.TightMultiply(.5).TightMultiply(arc.Circle.Radius).TightMultiply(stretch);
        return addedReach.TightAdd(evaluationError).High <= tolerance;
    }
}
