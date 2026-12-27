// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype/pull.rs::{pull,place,partners,moved_points},
// engine/src/forms_prototype.rs::set_hierarchical and forms_prototype/placement.rs::local_targets.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A single projection, response solve and read-back over an authored hierarchy.</summary>
/// <param name="Status">The stage reached before finishing or refusing the edit.</param>
/// <param name="Plan">World-space initial landings and skipped controls. Null if the source was unavailable.</param>
/// <param name="Fit">Local authored details, evaluator and fitted points. Null on refusal.</param>
/// <param name="Positions">World coordinates of installed leaders in pick order. Empty on refusal.</param>
/// <param name="LargestMove">Maximum world displacement from a leader's picked position. Zero on refusal.</param>
/// <param name="Distance">Signed distance range on the complete target, null on refusal or incomplete measurement.</param>
public sealed record FormRefinedAppliedPull(FormPullApplyStatus Status, FormControlPullPlan? Plan, FormLevelPullFit? Fit,
    ImmutableArray<FormControlMove> Positions, double LargestMove, (double Minimum, double Maximum)? Distance);

public static partial class FormTargetPull
{
    /// <summary>Pulls visible Form points in model space and solves for replacements on their editing levels.</summary>
    /// <param name="body">Exact target solid or sheet in world coordinates.</param>
    /// <param name="root">Authored quad net in its local frame, before detail edits.</param>
    /// <param name="history">Ordinary logical splits, local details and sharpness. Deleted slots are unsupported.</param>
    /// <param name="options">World-space projection settings. The default selection is every visible logical point,
    /// by ascending evaluator ID. Explicit picks keep their order. Frozen points hold evaluator controls.
    /// Locked IDs are excluded from picking only.</param>
    /// <param name="previewLevels">Additional preview subdivisions of the evaluated hierarchy, zero through four.</param>
    /// <param name="surface">Fit the displayed limit stations when true, the evaluator controls otherwise.</param>
    /// <param name="result">Initial plan and final report. Only a successful fit supplies replacement detail rows.</param>
    /// <param name="placement">Local-to-world rigid placement of the authored cage. Defaults to identity.</param>
    /// <param name="symmetry">Optional current circular correspondence in local evaluator space.</param>
    /// <param name="cancellationToken">Cancels evaluation or projection before publishing any replacement rows.</param>
    /// <returns>True if at least one eligible leader can land and the joint solve and read-back both succeed.</returns>
    /// <remarks>Normal rays always use the original control cycles of the logical charts, including
    /// exposed junctions. Station positions follow the requested point space. The nearest meeting of an
    /// orbit supplies its leader. Every turned copy counts in the response system. A held fine point
    /// can require a compensating detail during a coarse placement. The hierarchy reports
    /// <see cref="FormPullVerdict.NotMeasured"/> without a clearance proof or corrective raise.
    /// The caller retains the source net, placement, splits, holds and crease definitions. This entry
    /// covers ordinary authored quad refinements without matching, profile or derived wall constraints.</remarks>
    /// <exception cref="ArgumentException">The target, picks, binding or projection settings are invalid.</exception>
    /// <exception cref="ArithmeticException">A ray or partner could not be evaluated.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryApplyRefinedPull(Brep body, FormControlCage3d root, FormRefinedHistory history,
        FormCircularPullOptions options, int previewLevels, bool surface, out FormRefinedAppliedPull result,
        Frame3d placement = default, FormCircularSymmetry3d? symmetry = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(root);
        ArgumentNullException.ThrowIfNull(history);
        ArgumentNullException.ThrowIfNull(options);
        cancellationToken.ThrowIfCancellationRequested();
        if (previewLevels is < 0 or > 4)
            throw new ArgumentOutOfRangeException(nameof(previewLevels));
        if (!(placement.Origin.OffsetFrom(default).MaximumMagnitude <= 100_000) ||
            !Transform3d.AreProperFrameAxes(placement.XAxis, placement.YAxis, placement.ZAxis, 1e-8))
            throw new ArgumentException("Expected a finite rigid placement in the editable frame.", nameof(placement));

        result = new(FormPullApplyStatus.PreviewUnavailable, null, null, [], 0, null);
        if (!history.DeletedFaces.IsDefaultOrEmpty ||
            !root.TryBuildLevelLayout(history.Splits.AsSpan(), out var layout, levels: history.Levels.AsSpan(),
                creases: history.Creases.AsSpan(), cornerSharpness: history.CornerSharpness.AsSpan(),
                cancellationToken: cancellationToken))
            return false;

        var net = layout.Evaluator;
        FormCircularSymmetry3d? worldTurn = null;
        if (symmetry is not null &&
            (!symmetry.TryRebindRefined(layout, out var bound, cancellationToken) ||
                !bound.Partners.SequenceEqual(symmetry.Partners)))
            throw new ArgumentException("The correspondence does not belong to this refined net.", nameof(symmetry));

        // Logical cycles omit the interior stations of unsplit charts. In
        // particular the default request must not use SelectedControls on
        // the uniform evaluator, which would include those hidden stations.
        var chosen = options.Selection;
        if (chosen.IsDefault)
        {
            var visible = new SortedSet<int>();
            foreach (var cycle in layout.Skin.Faces)
                foreach (var id in cycle)
                    visible.Add(id);
            chosen = [.. visible];
        }
        foreach (var id in chosen)
            if ((uint)id >= (uint)layout.ControlLevels.Length || layout.ControlLevels[id] < 0)
                throw new ArgumentException("Select visible evaluator controls.", nameof(options));

        var held = new SortedSet<int>();
        foreach (var id in options.Frozen.AsSpan())
        {
            if ((uint)id >= (uint)layout.ControlLevels.Length || layout.ControlLevels[id] < 0)
                throw new ArgumentException("Only a visible control may be held.", nameof(options));
            if (symmetry is null)
                held.Add(id);
            else
                held.UnionWith(symmetry.GetOrbit(id));
        }

        if (!FormControlCage3d.TryReadLevelLandings(net, previewLevels, surface, out var source))
            return false;
        var controls = new Point3d[net.Controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            controls[i] = placement.ToWorld(net.Controls[i]);
            source[i] = placement.ToWorld(source[i]);
            if (!controls[i].IsFinite || !source[i].IsFinite)
                return false;
        }

        // A T junction contributes to the long visible side too. The pin
        // uses the entire oriented logical polygon even for a limit pick.
        var normals = options.AlongNormals ? PointNormals(controls, layout.Skin.Faces.AsSpan()) : null;
        var faces = net.Faces.Select(f => new CageQuad(f[0], f[1], f[2], f[3])).ToArray();
        var starts = new FormControlCage3d(source, faces);
        if (symmetry is not null &&
            !FormCircularSymmetry3d.TryCreate(new(controls, faces), placement.ToWorld(symmetry.Point),
                placement.ToWorld(symmetry.Direction), symmetry.Sectors, symmetry.Partners, out worldTurn))
            return false;
        var picks = options with { Selection = chosen };
        if (!PlanControls(body, starts, worldTurn, picks, out var plan, cancellationToken, logicalNormals: normals))
        {
            result = new(FormPullApplyStatus.NoLanding, plan, null, [], 0, null);
            return false;
        }

        // The response budget counts actual constrained copies and holds
        // reached through the detail columns, independent of control/limit space.
        var authored = plan.Landings;
        var count = authored.Length;
        if (symmetry is not null)
            foreach (var landing in authored)
                if (symmetry.Partners[landing.Index] != landing.Index)
                    count += symmetry.Sectors - 1;
        var triangles = 2L * net.Faces.Length * (1 << (2 * previewLevels));
        if (count > 256 || triangles * count > 4_000_000)
        {
            var stage = surface && count > 256 ? FormPullApplyStatus.SurfacePointLimit : FormPullApplyStatus.ResponseBudget;
            result = new(stage, plan, null, [], 0, null);
            return false;
        }

        // Convert targets back only at the installation boundary. Face picks
        // and normal rays were resolved against the unmodified world stations.
        var targets = new FormControlMove[authored.Length];
        for (var i = 0; i < targets.Length; i++)
            targets[i] = new(authored[i].Index, placement.ToLocal(authored[i].Position));
        if (!TryFitLevelLandings(body, root, history.Splits.AsSpan(), history.Levels.AsSpan(), targets, options.Offset,
                previewLevels, surface, out var fit, held.ToArray(), symmetry, history.Creases.AsSpan(),
                history.CornerSharpness.AsSpan(), cancellationToken))
        {
            result = new(FormPullApplyStatus.EditRefused, plan, null, [], 0, null);
            return false;
        }

        // Report the installed leaders, not the raw intersections or copies.
        // Final material distances use every face of the body, even if the
        // initial rays could meet only a selected subset.
        var final = new Point3d[fit.Positions.Length];
        var stations = ImmutableArray.CreateBuilder<FormControlMove>(final.Length);
        var largest = 0d;
        for (var i = 0; i < final.Length; i++)
        {
            var (id, point) = fit.Positions[i];
            var station = placement.ToWorld(point);
            final[i] = station;
            stations.Add(new(id, station));
            largest = Math.Max(largest, Math.Sqrt(station.OffsetFrom(source[id]).LengthSquared));
        }
        var probes = PrepareBody(body).Measure(final);
        var minimum = double.PositiveInfinity;
        var maximum = double.NegativeInfinity;
        var measured = true;
        for (var i = 0; i < final.Length; i++)
        {
            if (probes[i] is not { } probe || SignedDistance(final[i], probe) is not { } gap)
            {
                measured = false;
                break;
            }
            minimum = Math.Min(minimum, gap.Value);
            maximum = Math.Max(maximum, gap.Value);
        }

        cancellationToken.ThrowIfCancellationRequested();
        result = new(FormPullApplyStatus.Placed, plan, fit, stations.MoveToImmutable(), largest,
            measured ? (minimum, maximum) : null);
        return true;
    }
}
