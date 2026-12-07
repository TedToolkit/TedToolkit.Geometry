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
            return CreateLinearSweep(splines, unit, distance, capEnds: capEnds, tolerance: modelTolerance);

        if (!(Math.Abs(taper.AngleDegrees) < 90) || !Enum.IsDefined(taper.Corner))
            throw new ArgumentOutOfRangeException(nameof(draft));
        if (CurvePlanarity.CompareProfilePerpendicular(splines, unit, perpendicularTolerance) != ToleranceVerdict.Yes)
            throw new ArgumentException("The draft profile must be proved perpendicular to the direction.", nameof(profile));
        if (!CurvePlanarity.TryGetSweepProfileNormal(splines, out var normal))
            throw new ArgumentException("The draft profile must have an oriented normal.", nameof(profile));
        var unitError = CertifiedGeometry.UnitComponentError;
        var alignment = CertifiedGeometry.DotUnitVectors(normal, unit, unitError, unitError);
        if (new BoundedScalar(Math.Abs(alignment.Value), alignment.ErrorBound).Above(.5) != ToleranceVerdict.Yes)
            throw new ArgumentException("The draft profile's normal must lie along the direction.", nameof(profile));

        // The taper's chart snaps a normal close to the Z axis and keeps its oriented side.
        var axis = Math.Abs(normal.Z) > .98 ? new Vector3d(0, 0, Math.Sign(normal.Z)) : normal;
        var height = Math.CopySign(distance, alignment.Value);
        var corner = taper.Corner;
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
}
