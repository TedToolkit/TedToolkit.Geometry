// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the axial cutting profile in solidcore/src/threads/catalogue.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The side of a thread pair.</summary>
public enum ThreadSide
{
    /// <summary>A thread on a shaft or screw.</summary>
    External,
    /// <summary>A thread in a nut or hole.</summary>
    Internal,
}

/// <summary>An axial groove section in radius and axial position, with its width furthest into the air.</summary>
/// <remarks>The directed corners begin at the inner radius on the negative side of the groove.</remarks>
public readonly record struct ThreadGrooveSection(ImmutableArray<Point2d> Corners, double AxialWidth);

/// <summary>A thread groove's cross-section between neighbouring teeth.</summary>
/// <param name="Side">The thread side. An internal groove runs outward from the crest toward the root.</param>
/// <param name="NegativeFlankRadians">The negative axial wall's angle from the radial direction.</param>
/// <param name="PositiveFlankRadians">The positive axial wall's angle from the radial direction.</param>
/// <param name="CrestRadius">The teeth's crest radius in millimetres.</param>
/// <param name="CrestFlatWidth">The axial width of a tooth at its crest.</param>
/// <param name="RootRadius">The groove's root radius in millimetres.</param>
/// <param name="EngagementDepth">The basic radial depth of engagement with the mate.</param>
/// <param name="Pitch">The axial length of one tooth and one groove in millimetres.</param>
/// <param name="TaperOnDiameter">The change in diameter per unit axial length. A null value denotes a parallel thread.</param>
/// <param name="GaugeLength">The axial distance from the external small end to the taper gauge plane, if given.</param>
/// <param name="ThreadLength">The tapered external thread length from its small end, if given.</param>
public readonly record struct ThreadGroove(ThreadSide Side, double NegativeFlankRadians, double PositiveFlankRadians,
    double CrestRadius, double CrestFlatWidth, double RootRadius, double EngagementDepth, double Pitch,
    double? TaperOnDiameter = null, double? GaugeLength = null, double? ThreadLength = null)
{
    private bool IsInternal => Side == ThreadSide.Internal;
    internal double FlankSpread => Math.Tan(NegativeFlankRadians) + Math.Tan(PositiveFlankRadians);

    internal static bool TryCreateParallel(ThreadSide side, double negativeFlank, double positiveFlank, double crestDiameter,
        double pitchDiameter, double rootDiameter, double engagementDepth, double pitch, out ThreadGroove groove)
    {
        var spread = Math.Tan(negativeFlank) + Math.Tan(positiveFlank);
        var crestFlat = pitch / 2 - Math.Abs(crestDiameter - pitchDiameter) / 2 * spread;
        var rootFlat = pitch - crestFlat - Math.Abs(crestDiameter - rootDiameter) / 2 * spread;
        groove = new(side, negativeFlank, positiveFlank, crestDiameter / 2, crestFlat, rootDiameter / 2, engagementDepth, pitch);
        if (groove.IsCuttable(rootFlat))
            return true;
        groove = default;
        return false;
    }

    internal bool IsCuttable(double rootFlat) =>
        double.IsFinite(NegativeFlankRadians) && double.IsFinite(PositiveFlankRadians) && double.IsFinite(rootFlat) && rootFlat >= 0
        && IsFinitePositive(CrestRadius) && IsFinitePositive(RootRadius) && IsFinitePositive(CrestFlatWidth)
        && IsFinitePositive(EngagementDepth) && IsFinitePositive(Pitch)
        && (IsInternal ? RootRadius > CrestRadius : RootRadius < CrestRadius);

    internal static bool TryCreateSixtyDegree(ThreadSide side, double majorDiameter, double pitch, bool controlledRoot,
        out ThreadGroove groove, out double pitchDiameter, out double internalMinorDiameter)
    {
        var height = pitch * Math.Sqrt(3) / 2;
        pitchDiameter = majorDiameter - 3 * height / 4;
        internalMinorDiameter = majorDiameter - (controlledRoot ? 9 * height / 8 : 5 * height / 4);
        var externalRoot = controlledRoot ? majorDiameter - 4 * height / 3 : internalMinorDiameter;
        var (crest, root) = side == ThreadSide.Internal ? (internalMinorDiameter, majorDiameter) : (majorDiameter, externalRoot);
        var flank = double.DegreesToRadians(30);
        return TryCreateParallel(side, flank, flank, crest, pitchDiameter, root, (majorDiameter - internalMinorDiameter) / 2, pitch, out groove);
    }

    internal bool TryPlaceParallel(ThreadSizeLimits limits, double basicPitchDiameter, double basicMajorDiameter,
        double basicInternalMinorDiameter, double scale, out ThreadGroove groove)
    {
        var pitchDiameter = PlaceDiameter(limits.Pitch, basicPitchDiameter, scale);
        var movement = pitchDiameter - basicPitchDiameter;
        var crest = PlaceDiameter(IsInternal ? limits.Minor : limits.Major, 2 * CrestRadius + movement, scale);
        var root = PlaceDiameter(IsInternal ? limits.Major : limits.Minor, 2 * RootRadius + movement, scale);
        var crestRadius = crest / 2;
        var rootRadius = root / 2;
        var direction = IsInternal ? -1 : 1;
        var spread = FlankSpread;
        var tooth = CrestFlatWidth + direction * (CrestRadius - basicPitchDiameter / 2) * spread;
        var crestFlat = tooth - direction * (crestRadius - pitchDiameter / 2) * spread;
        var rootFlat = Pitch - crestFlat - direction * (crestRadius - rootRadius) * spread;
        groove = this with
        {
            CrestRadius = crestRadius,
            CrestFlatWidth = crestFlat,
            RootRadius = rootRadius,
            EngagementDepth = IsInternal ? (basicMajorDiameter - crest) / 2 : (crest - basicInternalMinorDiameter) / 2,
        };
        if (groove.IsCuttable(rootFlat))
            return true;
        groove = default;
        return false;
    }

    private static double PlaceDiameter(ThreadDiameterLimits limits, double moved, double scale) =>
        (limits.Minimum, limits.Maximum) switch
        {
            ({ } minimum, { } maximum) => (minimum * scale + maximum * scale) / 2,
            ({ } minimum, null) => Math.Max(moved, minimum * scale),
            (null, { } maximum) => Math.Min(moved, maximum * scale),
            _ => moved,
        };

    private static bool IsFinitePositive(double value) => double.IsFinite(value) && value > 0;

    /// <summary>The external crest radius or internal root radius.</summary>
    public double MajorRadius => IsInternal ? RootRadius : CrestRadius;

    /// <summary>The major diameter at the free end where cutting starts, in millimetres.</summary>
    public double StartMajorDiameter => 2 * MajorRadius - (IsInternal ? 0 : TaperOnDiameter.GetValueOrDefault() * GaugeLength.GetValueOrDefault());

    /// <summary>The reach beyond the teeth into the air, limited by the neighbouring turn.</summary>
    public double Reach
    {
        get
        {
            var usual = (IsInternal ? .1 : .05) * Pitch;
            var spread = FlankSpread;
            return spread > 0 ? double.MinNumber(usual, CrestFlatWidth / (2 * spread)) : usual;
        }
    }

    /// <summary>Gets the axial groove width at a radius, extrapolating the flanks beyond the crest.</summary>
    public double GetWidth(double radius)
    {
        var depth = IsInternal ? radius - CrestRadius : CrestRadius - radius;
        return Pitch - CrestFlatWidth - depth * FlankSpread;
    }

    /// <summary>Gets the distances in the negative and positive axial directions with the root flat centred at zero.</summary>
    public (double Negative, double Positive) GetExtents(double radius)
    {
        var rootHalfWidth = GetWidth(RootRadius) / 2;
        var fromRoot = Math.Abs(radius - RootRadius);
        return (rootHalfWidth + fromRoot * Math.Tan(NegativeFlankRadians), rootHalfWidth + fromRoot * Math.Tan(PositiveFlankRadians));
    }

    /// <summary>Translates both radii by the change in the major radius.</summary>
    public ThreadGroove WithMajorDiameter(double majorDiameter)
    {
        var delta = majorDiameter / 2 - MajorRadius;
        return this with { CrestRadius = CrestRadius + delta, RootRadius = RootRadius + delta };
    }

    /// <summary>Creates the directed section a screw sweep carries to cut the groove from the supplied face radius.</summary>
    /// <remarks>A parallel internal cut extends by at most halfway towards the axis. A tapered section follows the signed taper.</remarks>
    public ThreadGrooveSection CreateSection(double faceRadius)
    {
        var reach = Reach;
        if (TaperOnDiameter is { } taper)
            return CreateTaperedSection(taper, reach);

        var crest = IsInternal ? double.MinNumber(faceRadius, CrestRadius) : double.MaxNumber(faceRadius, CrestRadius);
        var air = IsInternal ? Math.Max(crest - reach, crest / 2) : crest + reach;
        var (inner, outer) = IsInternal ? (air, RootRadius) : (RootRadius, air);
        var (innerNegative, innerPositive) = GetExtents(inner);
        var (outerNegative, outerPositive) = GetExtents(outer);
        return new([new(inner, -innerNegative), new(outer, -outerNegative), new(outer, outerPositive), new(inner, innerPositive)], GetWidth(air));
    }

    private ThreadGrooveSection CreateTaperedSection(double taper, double reach)
    {
        var orientation = IsInternal ? -1.0 : 1.0;
        var slope = orientation * taper / 2;
        var rootHalfWidth = GetWidth(RootRadius) / 2;
        var depth = orientation * (CrestRadius - RootRadius) + reach;
        var negativeTangent = Math.Tan(NegativeFlankRadians);
        var positiveTangent = Math.Tan(PositiveFlankRadians);
        var negative = -(rootHalfWidth + depth * negativeTangent) / (1 + slope * negativeTangent);
        var positive = (rootHalfWidth + depth * positiveTangent) / (1 - slope * positiveTangent);
        var edgeNegative = new Point2d(RootRadius + orientation * (depth + slope * negative), negative);
        var edgePositive = new Point2d(RootRadius + orientation * (depth + slope * positive), positive);
        var rootNegative = new Point2d(RootRadius, -rootHalfWidth);
        var rootPositive = new Point2d(RootRadius, rootHalfWidth);
        return new(IsInternal ? [edgeNegative, rootNegative, rootPositive, edgePositive] : [rootNegative, edgeNegative, edgePositive, rootPositive],
            positive - negative);
    }
}
