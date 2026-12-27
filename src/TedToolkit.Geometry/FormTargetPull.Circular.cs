// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype/pull.rs::{pull,held,partners} and
// feature-forms/src/pull.rs::partner_targets for a circular root control net.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Model-space inputs to a circular control pull.</summary>
/// <param name="Offset">Signed material offset in mm, nonnegative on a sheet.</param>
/// <param name="Selection">Distinct control IDs in pick order. Omit for all controls referenced by faces, by ID.</param>
/// <param name="Faces">Distinct target face IDs for the initial meeting only. Omit for all faces.</param>
/// <param name="Direction">Cast along both senses of this fixed direction. Omit to use nearest points.</param>
/// <param name="AlongNormals">Use the cage normal at each point instead of a fixed direction or nearest point.</param>
/// <param name="MaxDistance">Optional positive reach from a chosen control to its landing.</param>
/// <param name="Locked">Controls on a fixed rim, with their turned copies.</param>
/// <param name="Frozen">Frozen controls. One ID freezes the complete orbit.</param>
public sealed record FormCircularPullOptions(double Offset = 0, ImmutableArray<int> Selection = default,
    ImmutableArray<BrepFaceId> Faces = default, Vector3d? Direction = null, bool AlongNormals = false,
    double? MaxDistance = null, ImmutableArray<int> Locked = default, ImmutableArray<int> Frozen = default);

/// <summary>The stage at which a selected control could not lead its orbit.</summary>
public enum FormCircularPullSkip
{
    /// <summary>The control is on the fixed rim.</summary>
    Locked,
    /// <summary>The control or a turned copy is frozen.</summary>
    Frozen,
    /// <summary>The target could not be measured at a required position.</summary>
    Unmeasured,
    /// <summary>The cage did not supply a usable normal.</summary>
    NoDirection,
    /// <summary>Both rays missed.</summary>
    NoCrossing,
    /// <summary>An unpicked face blocked a selected crossing.</summary>
    Occluded,
    /// <summary>The required move exceeds the requested distance.</summary>
    OutOfReach,
    /// <summary>The material side could not be established.</summary>
    Unclassified,
    /// <summary>The cast touched the body without crossing it.</summary>
    Touching,
    /// <summary>The nearest offset lacks a usable normal.</summary>
    NoNormal,
    /// <summary>The offset could not be reached without passing through the material boundary.</summary>
    OffsetUnreachable,
    /// <summary>The offset would carry the point through the sheet.</summary>
    AcrossSheet,
    /// <summary>The axis projection holds the control at its current position.</summary>
    HeldOnAxis,
}

/// <summary>One selected control that cannot move, with a signed best distance for a missed walk.</summary>
public readonly record struct FormCircularPullRejection(int Index, FormCircularPullSkip Reason, double? Distance = null);

/// <summary>The initial control placement before any limit-surface checks or clearance adjustments.</summary>
/// <param name="Leaders">One landed control per successful orbit in selection order.</param>
/// <param name="Targets">Constrained positions including every partner in increasing control order.</param>
/// <param name="Skipped">The selected points refused by the target, constraints or reach, in processing order.
/// A partner that follows the orbit leader has no separate refusal.</param>
public readonly record struct FormCircularPullPlan(ImmutableArray<int> Leaders,
    ImmutableArray<FormControlMove> Targets, ImmutableArray<FormCircularPullRejection> Skipped);

public static partial class FormTargetPull
{
    /// <summary>Finds the nearest selected member of each circular orbit and plans its initial control edit.</summary>
    /// <param name="body">The target solid or sheet in the cage's model frame.</param>
    /// <param name="cage">The source quad controls in a single level.</param>
    /// <param name="symmetry">The recorded correspondence for the source cage.</param>
    /// <param name="options">Selection, projection, movement limits and protected controls.</param>
    /// <param name="plan">Accepted orbits plus the diagnostics, including diagnostics on refusal.</param>
    /// <param name="cancellationToken">Cancels between queries, walks and candidate checks.</param>
    /// <returns>True when at least one orbit landed. A refused plan has no targets.</returns>
    /// <remarks>The closest meeting wins before offset feasibility is tested. Ties use the first pick.
    /// The method plans control points in one common frame. The caller owns hierarchy evaluation,
    /// inverse surface fitting, clearance decisions and installation.</remarks>
    /// <exception cref="ArgumentException">The cage binding, request or selection is invalid.</exception>
    /// <exception cref="ArithmeticException">A ray or rotated landing could not be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryPlanCircularControls(Brep body, FormControlCage3d cage, FormCircularSymmetry3d symmetry,
        FormCircularPullOptions options, out FormCircularPullPlan plan, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(cage);
        ArgumentNullException.ThrowIfNull(symmetry);
        ArgumentNullException.ThrowIfNull(options);
        cancellationToken.ThrowIfCancellationRequested();
        if (!FormCircularSymmetry3d.TryCreate(cage, symmetry.Point, symmetry.Direction, symmetry.Sectors,
            symmetry.Partners, out _))
            throw new ArgumentException("The circular partners must belong to the given cage.", nameof(symmetry));
        var success = PlanControls(body, cage, symmetry, options, out var moves, cancellationToken);
        FormControlMove[] targets = [];
        if (success && !symmetry.TryConstrain(moves.Landings.AsSpan(), out targets))
            throw new ArithmeticException("A circular partner could not be placed at its new position.");
        cancellationToken.ThrowIfCancellationRequested();
        plan = new([.. moves.Landings.Select(move => move.Index)], [.. targets], moves.Skipped);
        return success;
    }

    private static bool PlanControls(Brep body, FormControlCage3d cage, FormCircularSymmetry3d? symmetry,
        FormCircularPullOptions options, out FormControlPullPlan plan, CancellationToken cancellationToken,
        FormControlCage3d? normalCage = null, Vector3d?[]? logicalNormals = null)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (options.Direction is { } vector && (options.AlongNormals || !vector.TryGetLengthAndDirection(out _, out _)))
            throw new ArgumentException("Choose either a nonzero finite direction or cage normals.", nameof(options));
        if (options.MaxDistance is { } limit && !(double.IsFinite(limit) && limit > 0))
            throw new ArgumentOutOfRangeException(nameof(options), "The maximum distance must be positive and finite.");
        var target = PrepareBody(body, options.Faces.IsDefault ? null : options.Faces);
        var offset = options.Offset;
        if (!(Math.Abs(offset) <= 1000) || target.IsSheet && offset < 0)
            throw new ArgumentOutOfRangeException(nameof(options), "The offset exceeds the target's signed range.");

        var count = cage.Controls.Length;
        var ids = SelectedControls(cage, options.Selection);
        var pins = new FormCircularPullSkip?[count];
        SetPins(options.Frozen, FormCircularPullSkip.Frozen);
        SetPins(options.Locked, FormCircularPullSkip.Locked);
        var lines = options.AlongNormals ? logicalNormals ?? ControlLines(normalCage ?? cage) : null;
        var meetings = new FormBodyPullTarget.Meeting[ids.Length];
        var nearest = new Dictionary<int, (int Slot, double Distance)>();
        for (var i = 0; i < ids.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = ids[i];
            var line = lines is null ? options.Direction : lines[id];
            var meeting = lines is not null && !line.HasValue
                ? new FormBodyPullTarget.Meeting(FormBodyPullStatus.NoDirection)
                : target.Meet(cage.Controls[id], line, cancellationToken);
            meetings[i] = meeting;
            if (pins[id].HasValue)
                continue;
            var group = symmetry is null ? id : symmetry.GetOrbit(id).Min();
            var distance = meeting.Hit?.Distance ?? double.PositiveInfinity;
            if (!nearest.TryGetValue(group, out var previous) || distance < previous.Distance)
                nearest[group] = (i, distance);
        }

        var reach = options.MaxDistance ?? double.PositiveInfinity;
        var tolerance = target.LandingTolerance;
        var canBoundReach = options.Faces.IsDefault && lines is null && options.Direction is null;
        var skipped = ImmutableArray.CreateBuilder<FormCircularPullRejection>();
        var kept = nearest.Values.Select(value => value.Slot).ToHashSet();
        var candidates = new List<int>();
        for (var i = 0; i < ids.Length; i++)
        {
            var id = ids[i];
            if (pins[id] is { } why)
                skipped.Add(new(id, why));
            else if (kept.Contains(i))
            {
                if (meetings[i].Hit is not { } hit)
                    skipped.Add(new(id, Rejection(meetings[i].Status)));
                else if (canBoundReach && hit.Distance - Math.Abs(offset) - tolerance > reach)
                    skipped.Add(new(id, FormCircularPullSkip.OutOfReach));
                else
                    candidates.Add(i);
            }
        }

        var starts = new List<FormPullStart>();
        var walking = new List<(int Index, Point3d From)>();
        foreach (var slot in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = ids[slot];
            var contact = target.StartMeeting(cage.Controls[id], offset, meetings[slot]);
            if (contact.Start is not { } start)
            {
                skipped.Add(new(id, Rejection(contact.Status)));
                continue;
            }
            starts.Add(start);
            walking.Add((id, start.Direction.HasValue ? start.Point : contact.Foot!.Value));
        }
        var results = Land(starts.ToArray(), offset, tolerance, target.Measure, cancellationToken);
        var landed = new List<FormControlMove>();
        for (var i = 0; i < results.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (id, from) = walking[i];
            var result = results[i];
            if (result.Point is not { } point)
            {
                skipped.Add(result.Status == FormPullStatus.Missed
                    ? new(id, FormCircularPullSkip.OffsetUnreachable, result.Distance)
                    : new(id, FormCircularPullSkip.Unmeasured));
                continue;
            }
            var source = cage.Controls[id];
            if (Distance(source, point) > reach)
                skipped.Add(new(id, FormCircularPullSkip.OutOfReach));
            else if (offset != 0 && target.Crosses(target.IsSheet ? source : from, point))
                skipped.Add(new(id, target.IsSheet ? FormCircularPullSkip.AcrossSheet : FormCircularPullSkip.OffsetUnreachable));
            else if (symmetry is not null && symmetry.Partners[id] == id && Held(symmetry, id, source, point, tolerance))
                skipped.Add(new(id, FormCircularPullSkip.HeldOnAxis));
            else
                landed.Add(new(id, point));
        }

        cancellationToken.ThrowIfCancellationRequested();
        var diagnostics = skipped.ToImmutable();
        var refusal = landed.Count == 0 ? NoGuideLanded(diagnostics, lines is not null || options.Direction is not null,
            candidates.Count != 0) : FormPullRefusal.None;
        plan = new([.. landed], [.. landed.Select(move => lines is null ? options.Direction : lines[move.Index])], diagnostics, refusal);
        return landed.Count > 0;

        void SetPins(ImmutableArray<int> indices, FormCircularPullSkip reason)
        {
            foreach (var index in indices.AsSpan())
            {
                if ((uint)index >= (uint)count)
                    throw new ArgumentException("A pinned control index is invalid.", nameof(options));
                if (symmetry is null)
                    pins[index] = reason;
                else
                    foreach (var copy in symmetry.GetOrbit(index))
                        pins[copy] = reason;
            }
        }

        static bool Held(FormCircularSymmetry3d turn, int id, Point3d source, Point3d point, double tolerance)
        {
            if (!turn.TryConstrain([new(id, point)], out var moves))
                throw new ArithmeticException("The fixed control could not be constrained to its axis.");
            var projected = moves[0].Position;
            return Distance(point, projected) > tolerance && Distance(source, projected) <= tolerance;
        }

        static double Distance(Point3d a, Point3d b) => Math.Sqrt(b.OffsetFrom(a).LengthSquared);
    }

    private static int[] SelectedControls(FormControlCage3d cage, ImmutableArray<int> selection)
    {
        if (!selection.IsDefault)
        {
            if (selection.IsEmpty || selection.Length > cage.Controls.Length)
                throw new ArgumentException("Select distinct controls or omit the selection.", nameof(selection));
            var used = new HashSet<int>();
            foreach (var id in selection)
                if ((uint)id >= (uint)cage.Controls.Length || !used.Add(id))
                    throw new ArgumentException("A selected control is missing or repeated.", nameof(selection));
            return selection.ToArray();
        }
        var visible = new SortedSet<int>();
        foreach (var face in cage.Faces)
            for (var k = 0; k < 4; k++)
                visible.Add(face[k]);
        return [.. visible];
    }

    private static Vector3d?[] ControlLines(FormControlCage3d cage)
    {
        var cycles = new ImmutableArray<int>[cage.Faces.Length];
        for (var i = 0; i < cycles.Length; i++)
        {
            var face = cage.Faces[i];
            cycles[i] = [face.A, face.B, face.C, face.D];
        }
        return PointNormals(cage.Controls, cycles);
    }

    private static FormCircularPullSkip Rejection(FormBodyPullStatus status) => status switch
    {
        FormBodyPullStatus.Unmeasured => FormCircularPullSkip.Unmeasured,
        FormBodyPullStatus.NoDirection => FormCircularPullSkip.NoDirection,
        FormBodyPullStatus.NoCrossing => FormCircularPullSkip.NoCrossing,
        FormBodyPullStatus.Occluded => FormCircularPullSkip.Occluded,
        FormBodyPullStatus.Unclassified => FormCircularPullSkip.Unclassified,
        FormBodyPullStatus.Touching => FormCircularPullSkip.Touching,
        FormBodyPullStatus.NoNormal => FormCircularPullSkip.NoNormal,
        _ => throw new InvalidOperationException("A ready walk must have an initial station."),
    };
}
