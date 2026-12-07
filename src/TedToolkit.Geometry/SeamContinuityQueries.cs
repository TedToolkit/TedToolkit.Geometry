// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the station measurements in SolidCore's query/continuity.rs.

namespace TedToolkit.Geometry;

/// <summary>A continuity measurement between two oriented face supports at a curve station.</summary>
/// <param name="Point">The station on the source curve.</param>
/// <param name="FirstFoot">The projected point and UV on the first face support.</param>
/// <param name="SecondFoot">The projected point and UV on the second face support.</param>
/// <param name="Gap">The G0 distance between the projected points.</param>
/// <param name="NormalAngleRadians">The G1 angle between the two oriented face normals.</param>
/// <param name="CurvatureJump">The G2 normal curvature jump across the seam.</param>
/// <param name="CurvatureChangeJump">The G3 jump of the arc-length derivative of normal curvature.</param>
/// <param name="CurvatureChangeRateJump">The G4 jump of the second arc-length derivative of normal curvature.</param>
public readonly record struct SeamContinuityMeasure(Point3d Point, BrepFacePoint FirstFoot, BrepFacePoint SecondFoot,
    double Gap, double NormalAngleRadians, double CurvatureJump, double CurvatureChangeJump, double CurvatureChangeRateJump);

/// <summary>A measured station at a normalized parameter of the full curve interval.</summary>
/// <param name="Fraction">The fraction from the start of the full interval.</param>
/// <param name="Measure">The measurements at that station.</param>
public readonly record struct SeamContinuityStation(double Fraction, SeamContinuityMeasure Measure);

/// <summary>Measures local G0 through G4 differences across a curve on two oriented face supports.</summary>
public static partial class SeamContinuityQueries
{
    /// <summary>Measures continuity across the two faces at one parameter of the guiding curve.</summary>
    /// <param name="curve">The curve that defines the station and tangent.</param>
    /// <param name="parameter">A finite parameter on the curve.</param>
    /// <param name="first">The first face and the reversal of its natural support normal.</param>
    /// <param name="second">The second face and the reversal of its natural support normal.</param>
    /// <param name="firstSeed">Optional starting parameters on the first support.</param>
    /// <param name="secondSeed">Optional starting parameters on the second support.</param>
    /// <returns>The measurements, or null when projection, tangent, or a regular section is unavailable.</returns>
    /// <remarks>The feet are on the natural supports. The values apply to this station.</remarks>
    public static SeamContinuityMeasure? Measure(ICurve3d curve, double parameter, (BrepFace Face, bool IsReversed) first,
        (BrepFace Face, bool IsReversed) second, Point2d? firstSeed = null, Point2d? secondSeed = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(first.Face, nameof(first));
        ArgumentNullException.ThrowIfNull(second.Face, nameof(second));
        if (firstSeed is { } a && !(double.IsFinite(a.X) && double.IsFinite(a.Y)))
            throw new ArgumentOutOfRangeException(nameof(firstSeed));
        if (secondSeed is { } b && !(double.IsFinite(b.X) && double.IsFinite(b.Y)))
            throw new ArgumentOutOfRangeException(nameof(secondSeed));
        return MeasureStation(curve, parameter, first, second, firstSeed, secondSeed);
    }

    /// <summary>Measures continuity at evenly spaced stations of a curve interval or a directed part of it.</summary>
    /// <param name="curve">The curve that defines the stations.</param>
    /// <param name="interval">The full finite curve interval in original parameters.</param>
    /// <param name="first">The first face and the reversal of its natural support normal.</param>
    /// <param name="second">The second face and the reversal of its natural support normal.</param>
    /// <param name="stationCount">The requested number of stations before unresolved stations are omitted.</param>
    /// <param name="startFraction">The first station as a fraction of the full interval.</param>
    /// <param name="endFraction">The last station as a fraction of the full interval.</param>
    /// <returns>Continuity measurements in traversal order, omitting unresolved stations.</returns>
    /// <remarks>Each successful projection seeds the next station. Both ends are requested when the count is at least two.</remarks>
    public static SeamContinuityStation[] Sample(ICurve3d curve, ParameterInterval interval, (BrepFace Face, bool IsReversed) first,
        (BrepFace Face, bool IsReversed) second, int stationCount, double startFraction = 0, double endFraction = 1)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(first.Face, nameof(first));
        ArgumentNullException.ThrowIfNull(second.Face, nameof(second));
        if (interval.IsInitial || interval.HasNegativeLength || !double.IsFinite(interval.Length))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!double.IsFinite(startFraction))
            throw new ArgumentOutOfRangeException(nameof(startFraction));
        if (!double.IsFinite(endFraction))
            throw new ArgumentOutOfRangeException(nameof(endFraction));
        ArgumentOutOfRangeException.ThrowIfNegative(stationCount);

        Point2d? firstSeed = null;
        Point2d? secondSeed = null;
        var stations = new List<SeamContinuityStation>();
        var steps = Math.Max(1, stationCount - 1);
        for (var i = 0; i < stationCount; i++)
        {
            var fraction = startFraction + (endFraction - startFraction) * ((double)i / steps);
            if (MeasureStation(curve, interval.Evaluate(fraction), first, second, firstSeed, secondSeed) is not { } measure)
                continue;
            stations.Add(new(fraction, measure));
            firstSeed = measure.FirstFoot.SurfaceParameters;
            secondSeed = measure.SecondFoot.SurfaceParameters;
        }
        return stations.ToArray();
    }

    private static SeamContinuityMeasure? MeasureStation(ICurve3d curve, double parameter,
        (BrepFace Face, bool IsReversed) first, (BrepFace Face, bool IsReversed) second, Point2d? firstSeed, Point2d? secondSeed)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var jet = curve.EvaluateJet(parameter, SplineKnotSide.Right);
        if (!jet.Position.IsFinite || !jet.FirstDerivative.TryGetLengthAndDirection(out var speed, out var tangent) ||
            !double.IsFinite(speed) ||
            !TryMeasureSide(first, jet.Position, tangent, firstSeed, out var a) ||
            !TryMeasureSide(second, jet.Position, tangent, secondSeed, out var b))
            return null;

        var dot = a.Normal.Dot(b.Normal);
        var gap = a.Foot.Point.OffsetFrom(b.Foot.Point).Length;
        // For opposed normals the second section reverses both its normal and its traversal.
        var sign = dot < 0 ? -1 : 1;
        return new(jet.Position, a.Foot, b.Foot, gap, Math.Acos(Math.Clamp(dot, -1, 1)),
            Math.Abs(a.Section.Curvature - sign * b.Section.Curvature),
            Math.Abs(a.Section.CurvatureChange - b.Section.CurvatureChange),
            Math.Abs(a.Section.CurvatureChangeRate - sign * b.Section.CurvatureChangeRate));
    }

    private static bool TryMeasureSide((BrepFace Face, bool IsReversed) side, Point3d point, Vector3d tangent, Point2d? seed,
        out SideMeasure measure)
    {
        measure = default;
        if (!Brep.TryProjectFaceSupport(side.Face, point, side.IsReversed, seed, out var drop, out var normal) ||
            !normal.Cross(tangent).TryNormalizeDirection(out var across))
            return false;
        Span<Vector3d> partials = stackalloc Vector3d[NormalSectionJetEvaluation.PartialCount];
        if (side.Face.Plane is { } plane)
        {
            partials.Clear();
            partials[0] = plane.AxisV;
            partials[NormalSectionJetEvaluation.Order] = plane.AxisU;
        }
        else
        {
            var uv = drop.Parameters;
            side.Face.NurbsForm.EvaluateDerivatives(uv.X, uv.Y, NormalSectionJetEvaluation.Order, partials);
        }
        if (!NormalSectionJetEvaluation.TryEvaluate(partials, normal, across, out var section))
            return false;
        measure = new(new(drop.Parameters, drop.Point), normal, section);
        return true;
    }

    private readonly record struct SideMeasure(BrepFacePoint Foot, Vector3d Normal, SurfaceNormalSectionJet Section);
}
