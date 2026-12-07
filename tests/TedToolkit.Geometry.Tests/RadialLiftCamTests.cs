using System.Collections.Immutable;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class RadialLiftCamTests
{
    /// <summary>Verifies the four pinned equations and their angular derivatives at one quarter of the stage.</summary>
    [Test]
    [Arguments(CamLiftLaw.Dwell, 2d, 0d, 0d)]
    [Arguments(CamLiftLaw.Linear, 4.5, 6.366197723675814, 0d)]
    [Arguments(CamLiftLaw.Harmonic, 3.464466094067262, 7.071067811865475, 14.142135623730951)]
    [Arguments(CamLiftLaw.Cycloidal, 2.908450569081047, 6.366197723675814, 25.464790894703256)]
    public async Task Should_evaluate_each_lift_law_in_angular_units(CamLiftLaw law, double lift, double slope,
        double acceleration)
    {
        var endLift = law == CamLiftLaw.Dwell ? 2 : 12;

        var values = RadialLiftCam.EvaluateStage(new(law, 90, 2, endLift), 0.25);

        await Assert.That(values.Lift).IsEqualTo(lift).Within(1e-12);
        await Assert.That(values.Slope).IsEqualTo(slope).Within(1e-12);
        await Assert.That(values.Acceleration).IsEqualTo(acceleration).Within(1e-12);
    }

    /// <summary>Verifies the pitch and surface radii, sampling budget, and exact seam of the pinned dwell.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(5d)]
    public async Task Should_sample_the_dwell_as_concentric_circles(double rollerRadius)
    {
        var specification = new CamSpecification(20, rollerRadius, [Dwell()]);

        var accepted = RadialLiftCamOperations.TryPlan(specification, out var result, out var refusal);

        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal.Kind).IsEqualTo(CamRefusalKind.None);
        var plan = result!;
        await Assert.That(plan.IsC0Continuous).IsTrue();
        await Assert.That(plan.IsC1Continuous).IsTrue();
        await Assert.That(plan.MaximumLeverRadius).IsEqualTo(0d);
        await Assert.That(plan.MaximumPressureAngleDegrees).IsEqualTo(0d);
        var pitchRadius = 20 + rollerRadius;
        await Assert.That(plan.MinimumConvexCurvatureRadius).IsEqualTo(pitchRadius).Within(1e-12);
        await Assert.That(plan.PitchPoints.Length).IsEqualTo(RadialLiftCam.DefaultSamplesPerStage);
        await Assert.That(plan.ProfilePoints.Length).IsEqualTo(plan.PitchPoints.Length);
        await Assert.That(plan.PitchPoints.Max(p => Math.Abs(double.Hypot(p.X, p.Y) - pitchRadius))).IsLessThan(1e-12);
        await Assert.That(plan.ProfilePoints.Max(p => Math.Abs(double.Hypot(p.X, p.Y) - 20))).IsLessThan(1e-12);
        var segment = plan.SegmentCurves.Single();
        await Assert.That(segment.Length).IsEqualTo(plan.ProfilePoints.Length + 1);
        await Assert.That(segment[^1]).IsEqualTo(segment[0]);
        await Assert.That(plan.ProfilePoints[^1]).IsNotEqualTo(plan.ProfilePoints[0]);
    }

    /// <summary>Verifies the known lever extrema and pressure-angle lower bound of the pinned smooth rises.</summary>
    [Test]
    [Arguments(CamLiftLaw.Harmonic, 25d, 4d, 10d)]
    [Arguments(CamLiftLaw.Cycloidal, 30d, 5d, 12d)]
    public async Task Should_report_the_kinematics_of_a_smooth_quarter_turn(CamLiftLaw law, double baseRadius,
        double rollerRadius, double lift)
    {
        var specification = new CamSpecification(baseRadius, rollerRadius,
            [new(law, 90, 0, lift), Dwell(90, lift), new(law, 90, lift, 0), Dwell(90)]);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out var refusal);

        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal.Kind).IsEqualTo(CamRefusalKind.None);
        var plan = result!;
        var peakLever = law == CamLiftLaw.Harmonic ? lift : 4 * lift / Math.PI;
        var midpointPressure = Math.Atan(peakLever / (baseRadius + rollerRadius + 0.5 * lift)) * 180 / Math.PI;
        await Assert.That(plan.MaximumLeverRadius).IsEqualTo(peakLever).Within(1e-12);
        await Assert.That(plan.MaximumPressureAngleDegrees).IsGreaterThanOrEqualTo(midpointPressure - 1e-12);
        await Assert.That(plan.MaximumLift).IsEqualTo(lift).Within(1e-12);
        await Assert.That(plan.MinimumLift).IsEqualTo(0d).Within(1e-12);
        await Assert.That(plan.IsC1Continuous).IsTrue();
        await Assert.That(plan.Stages.All(stage => stage.IsEntryC1Continuous)).IsTrue();
        await Assert.That(plan.Stages[2].StartAngleDegrees).IsEqualTo(180d);
        await Assert.That(plan.Stages[2].EndAngleDegrees).IsEqualTo(270d);
        await Assert.That(plan.SegmentCurves.Length).IsEqualTo(4);
    }

    /// <summary>Verifies the pinned two-stage spiral retains sharp corners with a knife-edge follower.</summary>
    [Test]
    public async Task Should_preserve_a_c0_only_linear_spiral_for_a_knife_edge()
    {
        var specification = LinearCycle(0);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out _);

        await Assert.That(accepted).IsTrue();
        var plan = result!;
        await Assert.That(plan.IsC0Continuous).IsTrue();
        await Assert.That(plan.IsC1Continuous).IsFalse();
        await Assert.That(plan.Stages.All(stage => !stage.IsEntryC1Continuous)).IsTrue();
        var lever = 10 / Math.PI;
        var pressure = Math.Atan(lever / 20) * 180 / Math.PI;
        await Assert.That(plan.MaximumLeverRadius).IsEqualTo(lever).Within(1e-12);
        await Assert.That(plan.MaximumPressureAngleDegrees).IsEqualTo(pressure).Within(1e-12);
        await Assert.That(plan.ProfilePoints.SequenceEqual(plan.PitchPoints)).IsTrue();
        await Assert.That(plan.SegmentCurves.Length).IsEqualTo(2);
        await Assert.That(plan.SegmentCurves[0][^1]).IsEqualTo(plan.SegmentCurves[1][0]);
    }

    /// <summary>Verifies a slope decrease on a stage boundary refuses a positive roller with zero curvature radius.</summary>
    [Test]
    public async Task Should_report_roller_undercut_at_the_convex_stage_entry()
    {
        var accepted = RadialLiftCam.TryPlan(LinearCycle(1), out var result, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(CamRefusalKind.Undercut);
        await Assert.That(refusal.StageIndex).IsEqualTo(1);
        await Assert.That(refusal.AngleDegrees).IsEqualTo(180d);
        await Assert.That(refusal.Value).IsEqualTo(0d);
        await Assert.That(refusal.RelatedValue).IsEqualTo(1d);
    }

    /// <summary>Verifies the pinned oversized roller refuses a smooth but excessively curved pitch.</summary>
    [Test]
    public async Task Should_report_roller_undercut_on_a_smooth_stage()
    {
        var specification = new CamSpecification(10, 20,
            [new(CamLiftLaw.Harmonic, 60, 0, 15), new(CamLiftLaw.Harmonic, 60, 15, 0), Dwell(240)]);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(CamRefusalKind.Undercut);
        await Assert.That(refusal.Value is > 0 and <= 20.0001).IsTrue();
        await Assert.That(refusal.RelatedValue).IsEqualTo(20d);
    }

    /// <summary>Verifies a concave entry across the seam adds one roller-centred fillet to the surface samples.</summary>
    [Test]
    public async Task Should_sample_an_eight_step_concave_roller_fillet_at_the_seam()
    {
        const double lift = 0.8e-6 * (120 * Math.PI / 180);
        var specification = new CamSpecification(20, 5,
            [new(CamLiftLaw.Linear, 120, 0, lift), Dwell(120, lift), new(CamLiftLaw.Linear, 120, lift, 0)], 8);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out _);

        await Assert.That(accepted).IsTrue();
        var plan = result!;
        await Assert.That(plan.IsC1Continuous).IsFalse();
        await Assert.That(plan.Stages[0].IsEntryC1Continuous).IsFalse();
        await Assert.That(plan.Stages.Skip(1).All(stage => stage.IsEntryC1Continuous)).IsTrue();
        await Assert.That(plan.PitchPoints.Length).IsEqualTo(24);
        await Assert.That(plan.ProfilePoints.Length).IsEqualTo(32);
        await Assert.That(plan.SegmentCurves.Length).IsEqualTo(4);
        var fillet = plan.SegmentCurves[0];
        var center = plan.PitchPoints[0];
        await Assert.That(fillet.Length).IsEqualTo(9);
        await Assert.That(plan.ProfilePoints.Take(8).SequenceEqual(fillet.Take(8))).IsTrue();
        await Assert.That(fillet.Max(p => Math.Abs(double.Hypot(p.X - center.X, p.Y - center.Y) - 5))).IsLessThan(1e-12);
        await Assert.That(fillet[0].Y).IsLessThan(0d);
        await Assert.That(fillet[^1].Y).IsGreaterThan(0d);
        await Assert.That(plan.SegmentCurves[^1][^1]).IsEqualTo(fillet[0]);
    }

    /// <summary>Verifies invalid base and roller radii fail before geometry evaluation.</summary>
    [Test]
    [Arguments(0d, 0d, CamRefusalKind.InvalidBaseRadius)]
    [Arguments(double.NaN, 0d, CamRefusalKind.InvalidBaseRadius)]
    [Arguments(10_001d, 0d, CamRefusalKind.InvalidBaseRadius)]
    [Arguments(20d, -1d, CamRefusalKind.InvalidRollerRadius)]
    [Arguments(20d, double.PositiveInfinity, CamRefusalKind.InvalidRollerRadius)]
    public async Task Should_refuse_invalid_radii(double baseRadius, double rollerRadius, CamRefusalKind expected)
    {
        var specification = new CamSpecification(baseRadius, rollerRadius, [Dwell()]);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(expected);
    }

    /// <summary>Verifies stage and sample budgets fail before curve allocation.</summary>
    [Test]
    [Arguments(0, 36, CamRefusalKind.EmptyStages)]
    [Arguments(65, 8, CamRefusalKind.TooManyStages)]
    [Arguments(1, 7, CamRefusalKind.InvalidSamplesPerStage)]
    [Arguments(1, 361, CamRefusalKind.InvalidSamplesPerStage)]
    [Arguments(12, 360, CamRefusalKind.TooManySamples)]
    public async Task Should_enforce_stage_and_sample_budgets(int stages, int samples, CamRefusalKind expected)
    {
        var specification = new CamSpecification(20, 0, [.. Enumerable.Repeat(Dwell(), stages)], samples);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(expected);
    }

    /// <summary>Verifies the maximum stage count and exact combined budget remain admissible.</summary>
    [Test]
    public async Task Should_admit_the_exact_stage_and_combined_sample_limits()
    {
        var stages = RadialLiftCam.MaximumStages;
        var samplesPerStage = RadialLiftCam.MaximumTotalSamples / stages;
        var radius = RadialLiftCam.MaximumRadius;
        var specification = new CamSpecification(radius, radius,
            [.. Enumerable.Repeat(Dwell(360d / stages), stages)], samplesPerStage);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out var refusal);

        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal.Kind).IsEqualTo(CamRefusalKind.None);
        var plan = result!;
        await Assert.That(plan.Stages.Length).IsEqualTo(stages);
        await Assert.That(plan.PitchPoints.Length).IsEqualTo(RadialLiftCam.MaximumTotalSamples);
        await Assert.That(plan.ProfilePoints.Length).IsEqualTo(plan.PitchPoints.Length);
    }

    /// <summary>Verifies local stage errors and the invalid accumulated sweep are distinguished.</summary>
    [Test]
    [Arguments(CamLiftLaw.Dwell, double.NaN, 0d, 0d, CamRefusalKind.InvalidStageSweep)]
    [Arguments(CamLiftLaw.Dwell, 180d, 0d, 0d, CamRefusalKind.TotalSweepNotFullCircle)]
    [Arguments(CamLiftLaw.Linear, 360d, 0d, 10_001d, CamRefusalKind.InvalidStageLift)]
    [Arguments(CamLiftLaw.Dwell, 360d, 0d, 5d, CamRefusalKind.DwellLiftChanged)]
    [Arguments((CamLiftLaw)99, 360d, 0d, 0d, CamRefusalKind.InvalidLiftLaw)]
    public async Task Should_report_the_cause_of_an_invalid_stage(CamLiftLaw law, double sweep, double start,
        double end, CamRefusalKind expected)
    {
        var specification = new CamSpecification(20, 0, [new(law, sweep, start, end)]);

        var accepted = RadialLiftCam.TryPlan(specification, out _, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(refusal.Kind).IsEqualTo(expected);
    }

    /// <summary>Verifies C0 mismatches at the join and closure retain the relevant lift values.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_distinguish_a_stage_gap_from_a_closure_gap(bool gapAtJoin)
    {
        ImmutableArray<CamStage> stages = gapAtJoin
            ? [Dwell(180), new(CamLiftLaw.Linear, 180, 2, 0)]
            : [new(CamLiftLaw.Linear, 180, 0, 1), new(CamLiftLaw.Linear, 180, 1, 2)];

        var accepted = RadialLiftCam.TryPlan(new(20, 0, stages), out _, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(refusal.Kind).IsEqualTo(gapAtJoin ? CamRefusalKind.StageGap : CamRefusalKind.ClosureGap);
        await Assert.That(refusal.StageIndex).IsEqualTo(gapAtJoin ? (int?)1 : null);
        await Assert.That(refusal.Value).IsEqualTo(0d);
        await Assert.That(refusal.RelatedValue).IsEqualTo(2d);
    }

    /// <summary>Verifies a roller does not make a negative cam surface radius acceptable.</summary>
    [Test]
    public async Task Should_refuse_a_nonpositive_surface_radius_even_with_a_positive_pitch_radius()
    {
        var accepted = RadialLiftCam.TryPlan(new(10, 5, [Dwell(lift: -12)]), out _, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(refusal.Kind).IsEqualTo(CamRefusalKind.NonPositiveRadius);
        await Assert.That(refusal.StageIndex).IsEqualTo(0);
        await Assert.That(refusal.Value).IsEqualTo(-2d);
    }

    /// <summary>Verifies an unrepresentable angular derivative cannot escape in an accepted plan.</summary>
    [Test]
    public async Task Should_refuse_nonfinite_kinematics_for_an_underflowing_sweep()
    {
        var specification = new CamSpecification(20, 0,
            [new(CamLiftLaw.Linear, double.Epsilon, 0, 1), new(CamLiftLaw.Linear, 360, 1, 0)]);

        var accepted = RadialLiftCam.TryPlan(specification, out var result, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(refusal.Kind).IsEqualTo(CamRefusalKind.NonFiniteKinematics);
    }

    private static CamStage Dwell(double sweep = 360, double lift = 0) => new(CamLiftLaw.Dwell, sweep, lift, lift);

    private static CamSpecification LinearCycle(double rollerRadius) => new(20, rollerRadius,
        [new(CamLiftLaw.Linear, 180, 0, 10), new(CamLiftLaw.Linear, 180, 10, 0)]);
}
