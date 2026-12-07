// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/cam.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Identifies the lift law across one angular stage of a radial cam.</summary>
public enum CamLiftLaw
{
    /// <summary>Holds the follower at constant lift.</summary>
    Dwell,
    /// <summary>Changes lift at constant speed with respect to angle.</summary>
    Linear,
    /// <summary>Uses simple harmonic motion with zero slope at both ends.</summary>
    Harmonic,
    /// <summary>Uses cycloidal motion with zero slope and acceleration at both ends.</summary>
    Cycloidal,
}

/// <summary>Represents an angular interval in a radial cam cycle.</summary>
/// <param name="Law">The lift law used over the interval.</param>
/// <param name="SweepDegrees">The positive angular width, in degrees.</param>
/// <param name="StartLift">The starting radial lift above the cam base circle, in millimetres.</param>
/// <param name="EndLift">The ending radial lift above the cam base circle, in millimetres.</param>
public readonly record struct CamStage(CamLiftLaw Law, double SweepDegrees, double StartLift, double EndLift);

/// <summary>Represents an ordered radial cam cycle for a translating follower.</summary>
/// <param name="BaseRadius">The positive cam surface radius at zero lift, in millimetres.</param>
/// <param name="RollerRadius">The follower roller radius, in millimetres. Zero selects a knife-edge follower.</param>
/// <param name="Stages">Nonempty stages in increasing angle order starting at zero degrees.</param>
/// <param name="SamplesPerStage">The number of samples per stage in each combined curve, before any corner fillets.</param>
public readonly record struct CamSpecification(double BaseRadius, double RollerRadius, ImmutableArray<CamStage> Stages,
    int SamplesPerStage = RadialLiftCam.DefaultSamplesPerStage);

/// <summary>Identifies why a radial cam specification could not be planned.</summary>
public enum CamRefusalKind
{
    /// <summary>The plan was built.</summary>
    None,
    /// <summary>The base radius is non-finite, nonpositive, or above the supported limit.</summary>
    InvalidBaseRadius,
    /// <summary>The roller radius is non-finite, negative, or above the supported limit.</summary>
    InvalidRollerRadius,
    /// <summary>The specification contains no angular stages.</summary>
    EmptyStages,
    /// <summary>The number of angular stages exceeds the supported limit.</summary>
    TooManyStages,
    /// <summary>The sample count per stage is outside the supported range.</summary>
    InvalidSamplesPerStage,
    /// <summary>The total number of base samples exceeds the supported limit.</summary>
    TooManySamples,
    /// <summary>A stage uses an undefined lift law.</summary>
    InvalidLiftLaw,
    /// <summary>A stage sweep is non-finite, nonpositive, or greater than one turn within tolerance.</summary>
    InvalidStageSweep,
    /// <summary>A stage lift is non-finite or exceeds the supported magnitude.</summary>
    InvalidStageLift,
    /// <summary>The endpoint lifts of a dwell differ by more than the lift tolerance.</summary>
    DwellLiftChanged,
    /// <summary>The stage sweeps fail to sum to one turn within tolerance.</summary>
    TotalSweepNotFullCircle,
    /// <summary>Adjacent stages have mismatched lifts at their common boundary.</summary>
    StageGap,
    /// <summary>The final lift fails to match the first lift at the closed seam.</summary>
    ClosureGap,
    /// <summary>The cam radius is non-finite or reaches the minimum radius limit.</summary>
    NonPositiveRadius,
    /// <summary>The pitch curve would undercut the roller at a convex corner or at insufficient convex curvature.</summary>
    Undercut,
    /// <summary>The requested stage cannot be evaluated with finite kinematics.</summary>
    NonFiniteKinematics,
}

/// <summary>Represents a rejected cam parameter or geometric limit.</summary>
/// <param name="Kind">The reason the plan failed.</param>
/// <param name="StageIndex">The zero-based responsible stage, when the refusal concerns a specific stage.</param>
/// <param name="AngleDegrees">The angle where a geometric evaluation failed, in degrees, when available.</param>
/// <param name="Value">The rejected parameter, count, boundary value, or convex curvature radius, when available.</param>
/// <param name="RelatedValue">The second lift for a lift mismatch or the roller radius for an undercut, in millimetres.</param>
public readonly record struct CamRefusal(CamRefusalKind Kind, int? StageIndex = null, double? AngleDegrees = null,
    double? Value = null, double? RelatedValue = null);

/// <summary>Represents the kinematic report for an accepted cam stage.</summary>
/// <param name="Law">The motion law over the stage.</param>
/// <param name="StartAngleDegrees">The accumulated stage start angle, in degrees.</param>
/// <param name="EndAngleDegrees">The accumulated stage end angle, in degrees.</param>
/// <param name="StartLift">The specified lift at the start, in millimetres.</param>
/// <param name="EndLift">The specified lift at the end, in millimetres.</param>
/// <param name="MaximumLeverRadius">The peak absolute radial derivative at the check samples, in millimetres per radian.</param>
/// <param name="MaximumPressureAngleDegrees">The peak absolute pressure angle at the check samples, in degrees.</param>
/// <param name="MinimumConvexCurvatureRadius">The minimum sampled convex pitch radius, in millimetres, or null if no sample is convex.</param>
/// <param name="IsEntryC1Continuous">Whether the radial slopes on both sides of the stage entry agree within tolerance.</param>
public readonly record struct CamStageKinematics(CamLiftLaw Law, double StartAngleDegrees, double EndAngleDegrees,
    double StartLift, double EndLift, double MaximumLeverRadius, double MaximumPressureAngleDegrees,
    double? MinimumConvexCurvatureRadius, bool IsEntryC1Continuous);

/// <summary>Represents a checked radial cam cycle and its sampled pitch and cam surface curves.</summary>
/// <param name="BaseRadius">The cam surface radius at zero lift, in millimetres.</param>
/// <param name="RollerRadius">The follower roller radius, in millimetres. Zero represents a knife-edge follower.</param>
/// <param name="MaximumLift">The greatest sampled lift, in millimetres.</param>
/// <param name="MinimumLift">The least sampled lift, in millimetres.</param>
/// <param name="MaximumLeverRadius">The peak absolute radial derivative at the check samples, in millimetres per radian.</param>
/// <param name="MaximumPressureAngleDegrees">The peak absolute pressure angle at the check samples, in degrees.</param>
/// <param name="MinimumConvexCurvatureRadius">The minimum sampled convex pitch radius in millimetres, or the nominal pitch radius if no sample is convex.</param>
/// <param name="IsC0Continuous">Whether all stage lifts meet within tolerance, including across the seam. True for an accepted plan.</param>
/// <param name="IsC1Continuous">Whether all stage slopes meet within tolerance, including across the seam.</param>
/// <param name="Stages">Kinematic reports in input stage order.</param>
/// <param name="PitchPoints">Pitch-curve samples in angular order, without the terminal closure sample.</param>
/// <param name="ProfilePoints">Cam surface samples including any corner fillets, without the terminal closure sample.</param>
/// <param name="SegmentCurves">Open stage and fillet sample arrays including both endpoints. The last segment ends exactly at the first segment's start.</param>
public sealed record CamPlan(double BaseRadius, double RollerRadius, double MaximumLift, double MinimumLift,
    double MaximumLeverRadius, double MaximumPressureAngleDegrees, double MinimumConvexCurvatureRadius,
    bool IsC0Continuous, bool IsC1Continuous, ImmutableArray<CamStageKinematics> Stages,
    ImmutableArray<Point2d> PitchPoints, ImmutableArray<Point2d> ProfilePoints,
    ImmutableArray<ImmutableArray<Point2d>> SegmentCurves);

/// <summary>Plans radial lift cams with a translating knife-edge or roller follower.</summary>
public static class RadialLiftCam
{
    /// <summary>The maximum supported number of stages.</summary>
    public const int MaximumStages = 64;

    /// <summary>The maximum base radius, roller radius, or lift magnitude, in millimetres.</summary>
    public const double MaximumRadius = 10_000;

    /// <summary>The minimum base sample count per stage.</summary>
    public const int MinimumSamplesPerStage = 8;

    /// <summary>The default base sample count per stage.</summary>
    public const int DefaultSamplesPerStage = 36;

    /// <summary>The maximum base sample count per stage.</summary>
    public const int MaximumSamplesPerStage = 360;

    /// <summary>The maximum combined number of base samples across all stages.</summary>
    public const int MaximumTotalSamples = 4_096;

    private const double SweepTolerance = 1e-4;
    private const double LiftTolerance = 1e-6;
    private const double SlopeTolerance = 1e-6;
    private const double MinimumCamRadius = 1e-3;
    private const double UndercutMargin = 1e-4;
    private const double ConvexDenominatorFloor = 1e-12;
    private const int MinimumCheckSteps = 72;
    private const int ConcaveFilletSteps = 8;
    private const double DegreesToRadians = Math.PI / 180;
    private const double RadiansToDegrees = 180 / Math.PI;

    /// <summary>Evaluates the lift law at a normalized position within a stage.</summary>
    /// <param name="stage">A stage with a defined law, positive finite sweep, and finite endpoint lifts.</param>
    /// <param name="position">The fraction of the angular sweep, from zero to one inclusive.</param>
    /// <returns>Lift in millimetres and its first and second angular derivatives in millimetres per radian and per radian squared.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The position or stage is invalid, or the evaluation cannot yield finite values.</exception>
    public static (double Lift, double Slope, double Acceleration) EvaluateStage(CamStage stage, double position)
    {
        if (!(position >= 0 && position <= 1))
            throw new ArgumentOutOfRangeException(nameof(position));
        if (!Enum.IsDefined(stage.Law) || !double.IsFinite(stage.SweepDegrees) ||
            stage.SweepDegrees <= 0 || !double.IsFinite(stage.StartLift) || !double.IsFinite(stage.EndLift))
            throw new ArgumentOutOfRangeException(nameof(stage));

        var values = EvaluateUnchecked(stage, position);
        if (!double.IsFinite(values.Lift) || !double.IsFinite(values.Slope) || !double.IsFinite(values.Acceleration))
            throw new ArgumentOutOfRangeException(nameof(stage));
        return values;
    }

    /// <summary>Checks a full cam cycle and samples its pitch and surface curves.</summary>
    /// <param name="specification">The radii, lift stages, and sampling budget.</param>
    /// <param name="plan">The checked plan on success, or <see langword="null"/> on failure.</param>
    /// <param name="refusal">The reason and available numerical details when the plan cannot be built.</param>
    /// <returns><see langword="true"/> if the specification passes the continuity, radius, and undercut checks.</returns>
    /// <remarks>Each stage's curvature and kinematic extrema are checked at both endpoints and a grid of at least 72 subdivisions.</remarks>
    public static bool TryPlan(CamSpecification specification, [NotNullWhen(true)] out CamPlan? plan, out CamRefusal refusal)
    {
        plan = null;
        refusal = CheckBudget(specification);
        if (refusal.Kind != CamRefusalKind.None)
            return false;

        var stages = specification.Stages.AsSpan();
        Span<double> startAngles = stackalloc double[stages.Length];
        refusal = CheckStages(stages, startAngles);
        if (refusal.Kind != CamRefusalKind.None)
            return false;

        Span<bool> entryContinuity = stackalloc bool[stages.Length];
        refusal = CheckEntrySlopes(stages, startAngles, specification.RollerRadius, entryContinuity, out var continuous);
        if (refusal.Kind != CamRefusalKind.None)
            return false;

        var reports = ImmutableArray.CreateBuilder<CamStageKinematics>(stages.Length);
        refusal = MeasureStages(specification, startAngles, entryContinuity, reports, out var extrema);
        if (refusal.Kind != CamRefusalKind.None)
            return false;

        var (pitch, profile, segments) = SampleCurves(specification, startAngles, entryContinuity);
        plan = new(specification.BaseRadius, specification.RollerRadius, extrema.MaximumLift, extrema.MinimumLift,
            extrema.MaximumLever, extrema.MaximumPressure,
            extrema.MinimumCurvature ?? (specification.BaseRadius + specification.RollerRadius),
            true, continuous, reports.MoveToImmutable(), pitch, profile, segments);
        return true;
    }

    private static CamRefusal CheckBudget(CamSpecification specification)
    {
        var (baseRadius, rollerRadius, stages, samplesPerStage) = specification;
        if (!(baseRadius > 0 && baseRadius <= MaximumRadius))
            return new(CamRefusalKind.InvalidBaseRadius, Value: baseRadius);
        if (!(rollerRadius >= 0 && rollerRadius <= MaximumRadius))
            return new(CamRefusalKind.InvalidRollerRadius, Value: rollerRadius);
        if (stages.IsDefaultOrEmpty)
            return new(CamRefusalKind.EmptyStages);
        if (stages.Length > MaximumStages)
            return new(CamRefusalKind.TooManyStages, Value: stages.Length);
        if (samplesPerStage is < MinimumSamplesPerStage or > MaximumSamplesPerStage)
            return new(CamRefusalKind.InvalidSamplesPerStage, Value: samplesPerStage);

        var totalSamples = stages.Length * samplesPerStage;
        return totalSamples > MaximumTotalSamples ? new(CamRefusalKind.TooManySamples, Value: totalSamples) : default;
    }

    private static CamRefusal CheckStages(ReadOnlySpan<CamStage> stages, Span<double> startAngles)
    {
        var totalSweep = 0d;
        for (var index = 0; index < stages.Length; index++)
        {
            var stage = stages[index];
            if (!(stage.SweepDegrees > 0 && stage.SweepDegrees <= 360 + SweepTolerance))
                return new(CamRefusalKind.InvalidStageSweep, index, Value: stage.SweepDegrees);
            if (!(Math.Abs(stage.StartLift) <= MaximumRadius && Math.Abs(stage.EndLift) <= MaximumRadius))
                return new(CamRefusalKind.InvalidStageLift, index, Value: stage.StartLift, RelatedValue: stage.EndLift);
            if (!Enum.IsDefined(stage.Law))
                return new(CamRefusalKind.InvalidLiftLaw, index, Value: (int)stage.Law);
            if (stage.Law == CamLiftLaw.Dwell && Math.Abs(stage.EndLift - stage.StartLift) > LiftTolerance)
                return new(CamRefusalKind.DwellLiftChanged, index, Value: stage.StartLift, RelatedValue: stage.EndLift);

            startAngles[index] = totalSweep;
            totalSweep += stage.SweepDegrees;
        }
        if (Math.Abs(totalSweep - 360) > SweepTolerance)
            return new(CamRefusalKind.TotalSweepNotFullCircle, Value: totalSweep);

        for (var index = 1; index < stages.Length; index++)
        {
            var previous = stages[index - 1].EndLift;
            var current = stages[index].StartLift;
            if (Math.Abs(current - previous) > LiftTolerance)
                return new(CamRefusalKind.StageGap, index, Value: previous, RelatedValue: current);
        }
        var first = stages[0].StartLift;
        var last = stages[^1].EndLift;
        return Math.Abs(last - first) > LiftTolerance
            ? new(CamRefusalKind.ClosureGap, Value: first, RelatedValue: last)
            : default;
    }

    private static CamRefusal CheckEntrySlopes(ReadOnlySpan<CamStage> stages, ReadOnlySpan<double> startAngles,
        double rollerRadius, Span<bool> entryContinuity, out bool continuous)
    {
        continuous = true;
        var previous = EvaluateUnchecked(stages[^1], 1).Slope;
        for (var index = 0; index < stages.Length; index++)
        {
            var current = EvaluateUnchecked(stages[index], 0).Slope;
            if (!double.IsFinite(previous) || !double.IsFinite(current))
                return new(CamRefusalKind.NonFiniteKinematics, index, startAngles[index]);

            var entry = Math.Abs(current - previous) <= SlopeTolerance;
            entryContinuity[index] = entry;
            continuous &= entry;

            // A negative slope jump is a convex point of zero curvature radius.
            if (!entry && rollerRadius > 0 && current < previous - SlopeTolerance)
                return new(CamRefusalKind.Undercut, index, startAngles[index], 0, rollerRadius);
            previous = EvaluateUnchecked(stages[index], 1).Slope;
        }
        return default;
    }

    private static CamRefusal MeasureStages(CamSpecification specification, ReadOnlySpan<double> startAngles,
        ReadOnlySpan<bool> entryContinuity, ImmutableArray<CamStageKinematics>.Builder reports, out Extrema global)
    {
        var steps = Math.Max(specification.SamplesPerStage, MinimumCheckSteps);
        global = Extrema.Empty;
        for (var index = 0; index < specification.Stages.Length; index++)
        {
            var stage = specification.Stages[index];
            var extrema = Extrema.Empty;
            for (var sample = 0; sample <= steps; sample++)
            {
                var u = (double)sample / steps;
                var angle = startAngles[index] + u * stage.SweepDegrees;
                var (lift, slope, acceleration) = EvaluateUnchecked(stage, u);
                var camRadius = specification.BaseRadius + lift;
                if (!(camRadius > MinimumCamRadius && double.IsFinite(camRadius)))
                    return new(CamRefusalKind.NonPositiveRadius, index, angle, camRadius);
                if (!double.IsFinite(slope) || !double.IsFinite(acceleration))
                    return new(CamRefusalKind.NonFiniteKinematics, index, angle);

                var pitchRadius = camRadius + specification.RollerRadius;
                var lever = Math.Abs(slope);
                var pressure = Math.Atan(lever / pitchRadius) * RadiansToDegrees;
                var radiusSquared = pitchRadius * pitchRadius;
                var slopeSquared = slope * slope;
                var denominator = radiusSquared + 2 * slopeSquared - pitchRadius * acceleration;
                if (!double.IsFinite(denominator))
                    return new(CamRefusalKind.NonFiniteKinematics, index, angle);

                double? curvature = null;
                if (denominator > ConvexDenominatorFloor)
                {
                    var speed = Math.Sqrt(radiusSquared + slopeSquared);
                    var radius = speed * speed * speed / denominator;
                    if (!double.IsFinite(radius))
                        return new(CamRefusalKind.NonFiniteKinematics, index, angle);
                    if (specification.RollerRadius > 0 && radius <= specification.RollerRadius + UndercutMargin)
                        return new(CamRefusalKind.Undercut, index, angle, radius, specification.RollerRadius);
                    curvature = radius;
                }

                extrema.Include(lift, lift, lever, pressure, curvature);
            }

            global.Include(extrema.MinimumLift, extrema.MaximumLift, extrema.MaximumLever, extrema.MaximumPressure,
                extrema.MinimumCurvature);
            reports.Add(new(stage.Law, startAngles[index], startAngles[index] + stage.SweepDegrees,
                stage.StartLift, stage.EndLift, extrema.MaximumLever, extrema.MaximumPressure, extrema.MinimumCurvature,
                entryContinuity[index]));
        }
        return default;
    }

    private static (ImmutableArray<Point2d> Pitch, ImmutableArray<Point2d> Profile,
        ImmutableArray<ImmutableArray<Point2d>> Segments) SampleCurves(CamSpecification specification,
        ReadOnlySpan<double> startAngles, ReadOnlySpan<bool> entryContinuity)
    {
        var (baseRadius, rollerRadius, stages, samplesPerStage) = specification;
        var pitch = ImmutableArray.CreateBuilder<Point2d>(stages.Length * samplesPerStage);
        var profile = ImmutableArray.CreateBuilder<Point2d>();
        var segments = ImmutableArray.CreateBuilder<ImmutableArray<Point2d>>();
        for (var index = 0; index < stages.Length; index++)
        {
            var stage = stages[index];
            var start = startAngles[index];
            if (!entryContinuity[index] && rollerRadius > 0)
            {
                var previous = index == 0 ? stages[^1] : stages[index - 1];
                segments.Add(SampleFillet(previous, stage, start * DegreesToRadians, baseRadius, rollerRadius, profile));
            }

            var segment = ImmutableArray.CreateBuilder<Point2d>(samplesPerStage + 1);
            for (var sample = 0; sample <= samplesPerStage; sample++)
            {
                var u = (double)sample / samplesPerStage;
                var (lift, slope, _) = EvaluateUnchecked(stage, u);
                var (pitchPoint, camPoint, _) =
                    SamplePoint((start + u * stage.SweepDegrees) * DegreesToRadians, baseRadius, rollerRadius, lift, slope);
                segment.Add(camPoint);
                if (sample < samplesPerStage)
                {
                    pitch.Add(pitchPoint);
                    profile.Add(camPoint);
                }
            }
            segments.Add(segment.MoveToImmutable());
        }

        // Preserve the exact closing point despite rounding at zero versus one turn.
        var lastSegment = segments[segments.Count - 1];
        segments[segments.Count - 1] = lastSegment.SetItem(lastSegment.Length - 1, segments[0][0]);
        return (pitch.MoveToImmutable(), profile.ToImmutable(), segments.ToImmutable());
    }

    private static ImmutableArray<Point2d> SampleFillet(CamStage previous, CamStage current, double angle,
        double baseRadius, double rollerRadius, ImmutableArray<Point2d>.Builder profile)
    {
        var (previousLift, previousSlope, _) = EvaluateUnchecked(previous, 1);
        var (currentLift, currentSlope, _) = EvaluateUnchecked(current, 0);
        var (center, _, previousNormal) = SamplePoint(angle, baseRadius, rollerRadius, previousLift, previousSlope);
        var (_, _, currentNormal) = SamplePoint(angle, baseRadius, rollerRadius, currentLift, currentSlope);
        var first = Math.Atan2(-previousNormal.Y, -previousNormal.X);
        var sweep = Math.Atan2(-currentNormal.Y, -currentNormal.X) - first;
        if (sweep > Math.PI)
            sweep -= Math.Tau;
        else if (sweep < -Math.PI)
            sweep += Math.Tau;

        var points = ImmutableArray.CreateBuilder<Point2d>(ConcaveFilletSteps + 1);
        for (var step = 0; step <= ConcaveFilletSteps; step++)
        {
            var (sin, cos) = Math.SinCos(first + (double)step / ConcaveFilletSteps * sweep);
            var point = new Point2d(center.X + rollerRadius * cos, center.Y + rollerRadius * sin);
            points.Add(point);
            if (step < ConcaveFilletSteps)
                profile.Add(point);
        }
        return points.MoveToImmutable();
    }

    private static (Point2d Pitch, Point2d Surface, Vector2d Normal) SamplePoint(double angle, double baseRadius,
        double rollerRadius, double lift, double slope)
    {
        var radius = baseRadius + rollerRadius + lift;
        var (sin, cos) = Math.SinCos(angle);
        var pitch = new Point2d(radius * cos, radius * sin);
        var speed = double.Hypot(radius, slope);
        var normal = new Vector2d((radius * cos + slope * sin) / speed, (radius * sin - slope * cos) / speed);
        return (pitch, new(pitch.X - rollerRadius * normal.X, pitch.Y - rollerRadius * normal.Y), normal);
    }

    private static (double Lift, double Slope, double Acceleration) EvaluateUnchecked(CamStage stage, double u)
    {
        var delta = stage.EndLift - stage.StartLift;
        if (stage.Law == CamLiftLaw.Dwell || delta == 0)
            return (stage.StartLift, 0, 0);

        var beta = stage.SweepDegrees * DegreesToRadians;
        if (stage.Law == CamLiftLaw.Linear)
            return (stage.StartLift + delta * u, delta / beta, 0);
        if (stage.Law == CamLiftLaw.Harmonic)
        {
            var (sin, cos) = Math.SinCos(Math.PI * u);
            return (stage.StartLift + 0.5 * delta * (1 - cos), (0.5 * Math.PI * delta / beta) * sin,
                (0.5 * Math.PI * Math.PI * delta / (beta * beta)) * cos);
        }

        var (sine, cosine) = Math.SinCos(Math.Tau * u);
        return (stage.StartLift + delta * (u - sine / Math.Tau), (delta / beta) * (1 - cosine),
            (Math.Tau * delta / (beta * beta)) * sine);
    }

    private struct Extrema
    {
        internal static Extrema Empty => new() { MinimumLift = double.PositiveInfinity, MaximumLift = double.NegativeInfinity };

        internal double MinimumLift { get; private set; }
        internal double MaximumLift { get; private set; }
        internal double MaximumLever { get; private set; }
        internal double MaximumPressure { get; private set; }
        internal double? MinimumCurvature { get; private set; }

        internal void Include(double minimumLift, double maximumLift, double lever, double pressure, double? curvature)
        {
            MinimumLift = Math.Min(MinimumLift, minimumLift);
            MaximumLift = Math.Max(MaximumLift, maximumLift);
            MaximumLever = Math.Max(MaximumLever, lever);
            MaximumPressure = Math.Max(MaximumPressure, pressure);
            if (curvature is { } radius)
                MinimumCurvature = MinimumCurvature is { } previous ? Math.Min(previous, radius) : radius;
        }
    }
}
