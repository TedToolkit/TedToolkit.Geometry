// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype/pull.rs::{pull,partners,moved_points,place}, forms_prototype.rs::surface_solve_cost,
// feature-forms/src/matching.rs::evaluated_vertices and solidcore-forms/src/form_cage/pull.rs::largest_move.

namespace TedToolkit.Geometry;

/// <summary>Whether the end-to-end base Form pull could produce an edit.</summary>
public enum FormPullApplyStatus
{
    /// <summary>The proposal was installed and its final positions were read back.</summary>
    Placed,
    /// <summary>No point could be placed. The plan distinguishes the selection and walk refusals.</summary>
    NoLanding,
    /// <summary>The requested source surface could not be evaluated.</summary>
    PreviewUnavailable,
    /// <summary>More than 256 points, including partners, would enter a surface fit.</summary>
    SurfacePointLimit,
    /// <summary>The surface fit exceeds the preview face or point-triangle response budget.</summary>
    ResponseBudget,
    /// <summary>The landings could not be fitted and read back within the base-cage editing limits.</summary>
    EditRefused,
}

/// <summary>The complete result of a base-cage pull, including the proof over the edited surface.</summary>
/// <param name="Status">The placement decision, independent of whether the limit surface kept the offset.</param>
/// <param name="Cage">The new base cage, or the original input on refusal.</param>
/// <param name="Plan">Initial leader landings before constraints and skipped picks. Null if the source preview was unavailable.</param>
/// <param name="Fit">Read-back positions and affected and remaining clearance results. Null on refusal.</param>
/// <param name="LargestMove">Largest final leader displacement from its picked position, zero on refusal.</param>
/// <param name="Distance">Range of signed distances at the installed stations. Null on refusal or incomplete measurement.</param>
public sealed record FormAppliedPull(FormPullApplyStatus Status, FormControlCage3d Cage, FormControlPullPlan? Plan,
    FormPullFit? Fit, double LargestMove, (double Minimum, double Maximum)? Distance);

public static partial class FormTargetPull
{
    /// <summary>Projects independent picks, fits their landings and measures the resulting base Form against the target.</summary>
    /// <param name="body">Exact solid or sheet in the same model frame as the cage.</param>
    /// <param name="cage">Input base quad cage before the pull.</param>
    /// <param name="options">Projection and pick settings. Controls are independent and frozen picks stay fixed.</param>
    /// <param name="surfaceLevels">Use null to edit control positions directly. Zero through four specifies
    /// refinements before evaluating the limit positions to pick and refit.</param>
    /// <param name="result">The single proposed edit, or the original cage and the stage that refused it.</param>
    /// <param name="correct">Try to increase clearance following a failed or work-limited proof. A false value
    /// still checks the installed geometry.</param>
    /// <param name="creases">Authored subdivision creases, in base cage indices.</param>
    /// <param name="cornerSharpness">One authored corner sharpness per control, or empty.</param>
    /// <param name="cancellationToken">Cancels before exposing any edited geometry.</param>
    /// <returns>True after a successful edit and final report. A successful edit can still break the requested
    /// clearance. Consult the returned fit for separate verdicts on the affected region and its complement.</returns>
    /// <remarks>Uses ordinary quad Forms with no symmetry, hierarchy, matching, binding or profile.
    /// Fixed positions have no editable columns. Normals come from the original control cycles even on
    /// a surface pick. Count only successful surface landings against the response limits. The reach
    /// restriction governs initial placement. Reported distances and displacements include retained raises.</remarks>
    /// <exception cref="ArgumentException">A pick, target or pull setting is invalid.</exception>
    /// <exception cref="ArithmeticException">An intervening target crossing could not be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryApplyPull(Brep body, FormControlCage3d cage, FormCircularPullOptions options, int? surfaceLevels,
        out FormAppliedPull result, bool correct = true, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default) =>
        TryApplyBasePull(body, cage, null, options, surfaceLevels, out result, correct, creases, cornerSharpness,
            cancellationToken);

    /// <summary>Pulls one leader per picked circular orbit, installs its copies and checks the edited surface.</summary>
    /// <param name="body">Exact solid or sheet in the same model frame as the cage.</param>
    /// <param name="cage">Original base quad cage.</param>
    /// <param name="symmetry">Current circular partner IDs and rotation on the control cage.</param>
    /// <param name="options">Picks in request order, projection settings and initial reach. Holds cover whole orbits.</param>
    /// <param name="surfaceLevels">Null picks controls. Zero through four picks evaluated limit stations and
    /// specifies preview subdivisions before their inverse fit.</param>
    /// <param name="result">The complete edit and measurements, or the original cage and refusal stage.</param>
    /// <param name="correct">Allow clearance corrections through the same constrained fit.</param>
    /// <param name="creases">Authored subdivision creases in base cage indices.</param>
    /// <param name="cornerSharpness">One authored sharpness per control, or empty.</param>
    /// <param name="cancellationToken">Cancels before publishing an edit.</param>
    /// <returns>True for a completed placement, including one whose surface clearance was broken or unproven.</returns>
    /// <remarks>The nearest eligible picked member leads its group. Ties keep pick order. Its initial
    /// station and any retained correction drive the entire orbit. Surface budgets and proof regions include
    /// every partner. Positions, distance range and travel report only installed leaders, in pick order.
    /// The stored binding is checked against the original controls even for an asymmetric preview.</remarks>
    /// <exception cref="ArgumentException">The binding, picks, projection or target is invalid.</exception>
    /// <exception cref="ArithmeticException">An intervening target crossing could not be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryApplyCircularPull(Brep body, FormControlCage3d cage, FormCircularSymmetry3d symmetry,
        FormCircularPullOptions options, int? surfaceLevels, out FormAppliedPull result, bool correct = true,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(symmetry);
        return TryApplyBasePull(body, cage, symmetry, options, surfaceLevels, out result, correct, creases,
            cornerSharpness, cancellationToken);
    }

    private static bool TryApplyBasePull(Brep body, FormControlCage3d cage, FormCircularSymmetry3d? symmetry,
        FormCircularPullOptions options, int? surfaceLevels, out FormAppliedPull result, bool correct,
        ReadOnlySpan<SubdivisionCrease> creases, ReadOnlySpan<double> cornerSharpness, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(cage);
        ArgumentNullException.ThrowIfNull(options);
        cancellationToken.ThrowIfCancellationRequested();
        if (symmetry is not null && !FormCircularSymmetry3d.TryCreate(cage, symmetry.Point, symmetry.Direction,
            symmetry.Sectors, symmetry.Partners, out _))
            throw new ArgumentException("The circular partners must belong to the given cage.", nameof(symmetry));
        if (surfaceLevels is < 0 or > 4)
            throw new ArgumentOutOfRangeException(nameof(surfaceLevels));

        var starts = cage;
        if (surfaceLevels is { } preview)
        {
            if (!cage.TryReadFittedSurface(preview, creases, cornerSharpness, out var positions))
            {
                result = new(FormPullApplyStatus.PreviewUnavailable, cage, null, null, 0, null);
                return false;
            }
            starts = new(positions, cage.Faces);
        }

        // The ray's origin can be a displayed limit point while its normal
        // remains the authored control normal (pull.rs, before meetings).
        if (!PlanControls(body, starts, symmetry, options, out var plan, cancellationToken, cage))
        {
            result = new(FormPullApplyStatus.NoLanding, cage, plan, null, 0, null);
            return false;
        }
        if (surfaceLevels is { } levels)
        {
            // pull.rs::moved_points includes every copy, even if its
            // constrained station will happen to stay where it already is.
            // Planning has retained exactly one leader per disjoint orbit.
            var count = plan.Landings.Length;
            if (symmetry is not null)
                foreach (var leader in plan.Landings)
                    if (symmetry.Partners[leader.Index] != leader.Index)
                        count += symmetry.Sectors - 1;
            if (count > 256)
            {
                result = new(FormPullApplyStatus.SurfacePointLimit, cage, plan, null, 0, null);
                return false;
            }
            var faces = cage.Faces.Length * (1 << (2 * levels));
            if (faces > FormControlCage3d.MaximumFaces || 2L * faces * count > 4_000_000)
            {
                result = new(FormPullApplyStatus.ResponseBudget, cage, plan, null, 0, null);
                return false;
            }
        }

        // place checks only after a real edit and always refits trials from
        // the original cage. A refused trial has already been rolled back.
        if (!TryFitLandings(body, cage, plan.Landings.AsSpan(), options.Offset, surfaceLevels, out var fit,
                plan.Directions.AsSpan(), correct, symmetry: symmetry, creases: creases, cornerSharpness: cornerSharpness,
                cancellationToken: cancellationToken))
        {
            result = new(FormPullApplyStatus.EditRefused, cage, plan, null, 0, null);
            return false;
        }

        // Query the entire body, even where the initial projection used a
        // subset of its faces. Measure the actual fitted leaders in pick order.
        var measuring = PrepareBody(body);
        var final = new Point3d[fit.Positions.Length];
        var largest = 0d;
        for (var i = 0; i < final.Length; i++)
        {
            var (id, point) = fit.Positions[i];
            final[i] = point;
            largest = Math.Max(largest, Math.Sqrt(point.OffsetFrom(starts.Controls[id]).LengthSquared));
        }

        var minimum = double.PositiveInfinity;
        var maximum = double.NegativeInfinity;
        var known = true;
        for (var i = 0; i < final.Length; i += 256)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var samples = measuring.Measure(final.AsSpan(i, Math.Min(256, final.Length - i)));
            for (var j = 0; j < samples.Length; j++)
            {
                if (samples[j] is not { } probe || SignedDistance(final[i + j], probe) is not { } gap)
                {
                    known = false;
                    continue;
                }
                minimum = Math.Min(minimum, gap.Value);
                maximum = Math.Max(maximum, gap.Value);
            }
        }

        cancellationToken.ThrowIfCancellationRequested();
        result = new(FormPullApplyStatus.Placed, fit.Cage, plan, fit, largest, known ? (minimum, maximum) : null);
        return true;
    }
}
