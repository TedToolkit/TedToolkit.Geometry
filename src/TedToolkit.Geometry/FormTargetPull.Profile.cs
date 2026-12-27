// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/forms/profile.rs::{grid_faces,boundary,preview},
// engine/src/cmd/forms_prototype/pull.rs::{pull,place} and
// engine/src/forms_prototype.rs::{set_local,set_surface_local}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Why the input produced no accepted pull edit.</summary>
public enum FormPullRefusal
{
    /// <summary>At least one selected point landed.</summary>
    None,
    /// <summary>All selected points are on a fixed rim.</summary>
    FixedRim,
    /// <summary>All selected points are frozen.</summary>
    Frozen,
    /// <summary>The selection combines fixed rim and frozen points without a movable point.</summary>
    FixedAndFrozen,
    /// <summary>No meeting could be measured by a nearest-point query.</summary>
    NoMeeting,
    /// <summary>No selected line met the target.</summary>
    NoCrossing,
    /// <summary>Another face blocked the chosen faces in front of the selected lines.</summary>
    Occluded,
    /// <summary>No eligible candidate remained after the initial reach bound.</summary>
    OutOfReach,
    /// <summary>Initial candidates existed, but none could complete its move.</summary>
    NoLanding,
    /// <summary>The resulting guide positions would exceed the 100,000 mm local edit limit.</summary>
    EditLimit,
}

/// <summary>Uncoupled placements ready for a control edit, with selection diagnostics even on refusal.</summary>
/// <param name="Landings">Successful landings in pick order.</param>
/// <param name="Directions">Ray directions for those landings, or null entries for nearest pulls.</param>
/// <param name="Skipped">Rejected picks in processing order, with the best signed distance when measured.</param>
/// <param name="Refusal">Whole-request outcome. A refusal supplies no edits to apply.</param>
public sealed record FormControlPullPlan(ImmutableArray<FormControlMove> Landings, ImmutableArray<Vector3d?> Directions,
    ImmutableArray<FormCircularPullRejection> Skipped, FormPullRefusal Refusal);

/// <summary>Pull of a regular Form Surface guide chart in model coordinates.</summary>
/// <param name="Cage">Guide points after placement, or the unchanged input on refusal.</param>
/// <param name="Plan">Accepted indices and positions and the points that stayed in place.</param>
/// <param name="Clearance">The construction restriction on a successful edit, or null on refusal.</param>
/// <param name="LargestMove">Largest installed guide displacement, zero on refusal.</param>
/// <param name="Distance">Range of the signed final distances, omitted if any leader could not be measured.</param>
public sealed record FormProfilePullResult(FormControlCage3d Cage, FormControlPullPlan Plan, FormPullNotMeasured? Clearance,
    double LargestMove, (double Minimum, double Maximum)? Distance);

public static partial class FormTargetPull
{
    /// <summary>Plans the initial pull of independent controls in model coordinates.</summary>
    /// <param name="body">Exact measured solid or sheet.</param>
    /// <param name="cage">Uncoupled control points and their oriented quads.</param>
    /// <param name="options">The same selections, reach and protections used by circular pull, with one point per orbit.</param>
    /// <param name="plan">Successful landings and their lines for fitting, plus refusal diagnostics.</param>
    /// <param name="cancellationToken">Cancels the queries before returning a placement.</param>
    /// <returns>True when at least one point can be fitted.</returns>
    /// <remarks>Omitting a selection picks every referenced control in ascending ID order. Provide
    /// the landings and directions to <see cref="TryFitLandings"/> for a base-cage surface check.</remarks>
    /// <exception cref="ArgumentException">A point ID, direction, target, selection, offset or reach is invalid.</exception>
    /// <exception cref="ArithmeticException">An intervening face could not be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryPlanControls(Brep body, FormControlCage3d cage, FormCircularPullOptions options,
        out FormControlPullPlan plan, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(cage);
        ArgumentNullException.ThrowIfNull(options);
        return PlanControls(body, cage, null, options, out plan, cancellationToken);
    }

    /// <summary>Pulls interior guides of a regular Form Surface while keeping its authored rim fixed.</summary>
    /// <param name="body">Exact measured target in the guide chart's model frame.</param>
    /// <param name="grid">Evaluated guide positions indexed by row, U changing fastest. Supply a single logical chart.</param>
    /// <param name="u">Number of cells per row, 1 through 16.</param>
    /// <param name="v">Number of rows of cells, 1 through 16.</param>
    /// <param name="options">Selection, target faces, direction, offset, reach and protected points.
    /// Every rim station is locked automatically, including frozen corners.</param>
    /// <param name="result">Proposed edit or intact input with ordered refusals.</param>
    /// <param name="cancellationToken">Cancels before returning a modified guide chart.</param>
    /// <returns>True if at least one interior station landed and all edits fit the coordinate budget.</returns>
    /// <remarks>Form Surface preview points are the guides themselves. Both control and surface picks
    /// therefore use these positions directly. No inverse subdivision solve, clearance proof or raise
    /// is applicable. Authoring the dependent CAD face is a separate operation.</remarks>
    /// <exception cref="ArgumentException">A grid, binding, query or authored request is invalid.</exception>
    /// <exception cref="ArithmeticException">An intervening face could not be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryPullProfile(Brep body, FormControlCage3d grid, int u, int v, FormCircularPullOptions options,
        out FormProfilePullResult result, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(options);
        cancellationToken.ThrowIfCancellationRequested();
        ValidateProfile(grid, u, v);

        var locked = options.Locked.IsDefault ? ImmutableArray.CreateBuilder<int>() : options.Locked.ToBuilder();
        for (var j = 0; j <= v; j++)
        for (var i = 0; i <= u; i++)
            if (i == 0 || i == u || j == 0 || j == v)
                locked.Add(j * (u + 1) + i);
        var request = options with { Locked = locked.ToImmutable() };
        if (!TryPlanControls(body, grid, request, out var plan, cancellationToken))
        {
            result = new(grid, plan, null, 0, null);
            return false;
        }

        var points = grid.Controls.ToArray();
        var stations = new Point3d[plan.Landings.Length];
        var largest = 0d;
        for (var i = 0; i < stations.Length; i++)
        {
            var (index, point) = plan.Landings[i];
            if (!(Math.Sqrt(point.OffsetFrom(default).LengthSquared) <= CoordinateLimit))
            {
                result = new(grid, plan with { Landings = [], Directions = [], Refusal = FormPullRefusal.EditLimit }, null, 0, null);
                return false;
            }
            largest = Math.Max(largest, Math.Sqrt(point.OffsetFrom(points[index]).LengthSquared));
            points[index] = stations[i] = point;
        }

        // The requested faces constrain only the initial meeting. Report the
        // material-side distances at the installed guides to the entire body.
        var measuring = PrepareBody(body);
        var probes = measuring.Measure(stations);
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        for (var i = 0; i < stations.Length; i++)
        {
            if (probes[i] is not { } probe || SignedDistance(stations[i], probe) is not { } gap)
            {
                low = double.NaN;
                break;
            }
            low = Math.Min(low, gap.Value);
            high = Math.Max(high, gap.Value);
        }
        cancellationToken.ThrowIfCancellationRequested();
        result = new(new(points, grid.Faces), plan, new FormPullNotMeasured(options.Offset),
            largest, double.IsFinite(low) ? (low, high) : null);
        return true;
    }

    private static FormPullRefusal NoGuideLanded(ImmutableArray<FormCircularPullRejection> diagnostics, bool byLine,
        bool hadCandidates)
    {
        // pull.rs::nowhere distinguishes a rejection after the station and
        // offset walk from a request without a single possible starting point.
        if (hadCandidates)
            return FormPullRefusal.NoLanding;
        if (diagnostics.All(s => s.Reason is FormCircularPullSkip.Locked or FormCircularPullSkip.Frozen))
        {
            var rim = diagnostics.Any(s => s.Reason == FormCircularPullSkip.Locked);
            var frozen = diagnostics.Any(s => s.Reason == FormCircularPullSkip.Frozen);
            return rim && frozen ? FormPullRefusal.FixedAndFrozen : rim ? FormPullRefusal.FixedRim : FormPullRefusal.Frozen;
        }
        if (diagnostics.Any(s => s.Reason == FormCircularPullSkip.OutOfReach))
            return FormPullRefusal.OutOfReach;
        if (!byLine)
            return FormPullRefusal.NoMeeting;
        return diagnostics.Any(s => s.Reason == FormCircularPullSkip.Occluded)
            ? FormPullRefusal.Occluded : FormPullRefusal.NoCrossing;
    }

    internal static void ValidateProfile(FormControlCage3d grid, int u, int v)
    {
        if (u is < 1 or > 16 || v is < 1 or > 16 || grid.Controls.Length != (u + 1) * (v + 1) ||
            grid.Faces.Length != u * v)
            throw new ArgumentException("A Form Surface needs a regular grid of one to sixteen cells per direction.", nameof(grid));
        foreach (var point in grid.Controls)
            if (!Bounded(point))
                throw new ArgumentException("A guide is outside the model box.", nameof(grid));

        // grid_faces emits one of two whole-grid windings, in V then U order.
        var reversed = grid.Faces[0].A != 0;
        for (var j = 0; j < v; j++)
        for (var i = 0; i < u; i++)
        {
            var a = j * (u + 1) + i;
            var expected = reversed ? new CageQuad(a + u + 1, a + u + 2, a + 1, a) : new CageQuad(a, a + 1, a + u + 2, a + u + 1);
            if (grid.Faces[j * u + i] != expected)
                throw new ArgumentException("The Form Surface guide grid changed topology.", nameof(grid));
        }
    }
}
