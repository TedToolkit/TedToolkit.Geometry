// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plan_joints and the tool-face budget in SolidCore's solidcore-ops/src/plate_contact.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A proposed tab and slot joint between two indexed plates.</summary>
/// <param name="TabPlate">The plate that receives the tabs.</param>
/// <param name="ReceivingPlate">The plate that receives the slots.</param>
/// <param name="Plane">The outward plane on the receiving plate.</param>
/// <param name="Specification">The layout and tool dimensions for this pair.</param>
public sealed record TabSlotJointRequest(int TabPlate, int ReceivingPlate, Plane3d Plane, TabSlotSpecification Specification);

/// <summary>Identifies why a pair does not participate in a group of joints.</summary>
public enum TabSlotJointGroupStatus
{
    /// <summary>The pair has a geometric plan.</summary>
    Planned,
    /// <summary>The two plates do not admit a joint in the selected plane.</summary>
    PairRefused,
    /// <summary>An earlier joint assigned an incompatible axis to a shared plate.</summary>
    OtherDirection,
    /// <summary>A slot intersects or leaves too little material beside an earlier slot.</summary>
    MeetsOtherJoint,
}

/// <summary>The planning result for a request in a group of joints.</summary>
/// <param name="Status">The outcome of checking the pair and its earlier neighbors.</param>
/// <param name="Plan">The plan available for an accepted pair, including any refused individual tabs.</param>
/// <param name="EarlierJoint">The index of the earlier request that prevents this joint.</param>
/// <param name="Pair">The geometric contact diagnostic when the pair itself is refused.</param>
public sealed record TabSlotJointGroupEntry(TabSlotJointGroupStatus Status, TabSlotJointPlan? Plan = null,
    int? EarlierJoint = null, PlatePairResult? Pair = null);

/// <summary>The accepted plans, diagnostics, and summed tool sizes for one group of joints.</summary>
/// <param name="Joints">An entry for each requested joint, in input order.</param>
/// <param name="FacesPerPlate">The number of prism faces for each plate, counting each tool before the Booleans.</param>
public sealed record TabSlotJointGroupPlan(ImmutableArray<TabSlotJointGroupEntry> Joints, ImmutableArray<long> FacesPerPlate);

/// <summary>The budget outcome for the plate requiring the most tool faces.</summary>
/// <param name="Plate">The zero-based index of the plate.</param>
/// <param name="Faces">The number of tool faces on that plate.</param>
/// <param name="ExceedsMaximum">Whether the count exceeds the hard maximum. Otherwise this is a warning.</param>
public readonly record struct TabSlotToolFaceBudget(int Plate, long Faces, bool ExceedsMaximum);

public static partial class TabSlotPlanner
{
    /// <summary>The default maximum number of tool faces for one plate.</summary>
    public const long MaximumToolFaces = 2_000;

    /// <summary>The default count above which one plate receives a performance warning.</summary>
    public const long SlowToolFaces = 800;

    /// <summary>Plans a group of joints in order and checks shared axes and slot clearance.</summary>
    /// <param name="plates">The original bodies with indices referred to by each request.</param>
    /// <param name="requests">The requested joints, in the order used to settle conflicts.</param>
    /// <param name="tolerance">The positive finite contact tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels pair planning and conflict tests.</param>
    /// <returns>One result per request and tool face totals indexed by plate.</returns>
    /// <remarks>Joints that would cut nothing leave the axes available to subsequent joints.
    /// Slots cut from opposite faces of a receiving plate are compared in a common planar frame.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A plate index or the tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A planar contact or slot comparison cannot be determined.</exception>
    public static TabSlotJointGroupPlan PlanJoints(ReadOnlySpan<Brep> plates, ReadOnlySpan<TabSlotJointRequest> requests,
        double tolerance, CancellationToken cancellationToken = default)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var results = ImmutableArray.CreateBuilder<TabSlotJointGroupEntry>(requests.Length);
        var faceCounts = new long[plates.Length];
        var directions = new (Vector3d Axis, int Joint)?[plates.Length];
        var cuts = new List<(int Joint, Frame3d Frame, PlanarProfileRegion Outline)>?[plates.Length];
        for (var j = 0; j < requests.Length; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var request = requests[j];
            ArgumentNullException.ThrowIfNull(request);
            var tab = ReadPlate(plates, request.TabPlate);
            var receiving = ReadPlate(plates, request.ReceivingPlate);
            if (!tab.TryPrepareTabSlotJoint(receiving, request.Plane, request.Specification, tolerance, out var plan, out _,
                    out var pair, cancellationToken, measureMiss: true))
            {
                results.Add(new(TabSlotJointGroupStatus.PairRefused, Pair: pair));
                continue;
            }

            var receivingAxis = plan.Contact.Frame.ZAxis;
            var tabAxis = plan.Contact.Thickness.Faces!.Value.Upper.Normal;
            var misaligned = ConflictingDirection(directions[request.ReceivingPlate], receivingAxis) ??
                ConflictingDirection(directions[request.TabPlate], tabAxis);
            if (misaligned.HasValue)
            {
                results.Add(new(TabSlotJointGroupStatus.OtherDirection, EarlierJoint: misaligned));
                continue;
            }

            var proposed = plan.Stretches.SelectMany(stretch => stretch.Tabs).Where(entry => entry.CanApply).ToArray();
            var previousCuts = cuts[request.ReceivingPlate];
            var conflictingJoint = FindEarlierCut(previousCuts, plan.Contact.Frame, proposed,
                request.Specification.MinimumLand, tolerance, cancellationToken);
            if (conflictingJoint.HasValue)
            {
                results.Add(new(TabSlotJointGroupStatus.MeetsOtherJoint, EarlierJoint: conflictingJoint));
                continue;
            }

            results.Add(new(TabSlotJointGroupStatus.Planned, plan));
            if (proposed.Length == 0)
                continue;
            previousCuts ??= cuts[request.ReceivingPlate] = [];
            directions[request.ReceivingPlate] ??= (receivingAxis, j);
            directions[request.TabPlate] ??= (tabAxis, j);
            foreach (var entry in proposed)
            {
                previousCuts.Add((j, plan.Contact.Frame, entry.SlotOutline));
                faceCounts[request.TabPlate] += CountToolFaces(entry.TabOutline!);
                faceCounts[request.ReceivingPlate] += CountToolFaces(entry.SlotOutline);
            }
        }

        return new(results.MoveToImmutable(), ImmutableArray.CreateRange(faceCounts));
    }

    /// <summary>Applies the tool-face budget to the largest count, using the first plate for a tie.</summary>
    /// <param name="facesPerPlate">The nonnegative count of tool faces for each plate.</param>
    /// <param name="maximum">The nonnegative hard maximum.</param>
    /// <param name="slow">The nonnegative warning threshold.</param>
    /// <returns>The first plate with the greatest count when it exceeds either threshold, otherwise null.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A count or threshold is negative.</exception>
    public static TabSlotToolFaceBudget? CheckToolFaceBudget(ReadOnlySpan<long> facesPerPlate,
        long maximum = MaximumToolFaces, long slow = SlowToolFaces)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maximum);
        ArgumentOutOfRangeException.ThrowIfNegative(slow);
        var plate = -1;
        var faces = 0L;
        for (var i = 0; i < facesPerPlate.Length; i++)
        {
            var count = facesPerPlate[i];
            ArgumentOutOfRangeException.ThrowIfNegative(count, nameof(facesPerPlate));
            if (count > faces)
            {
                faces = count;
                plate = i;
            }
        }
        return faces > maximum || faces > slow ? new(plate, faces, faces > maximum) : null;
    }

    private static Brep ReadPlate(ReadOnlySpan<Brep> plates, int index)
    {
        if ((uint)index >= (uint)plates.Length)
            throw new ArgumentOutOfRangeException(nameof(index), "The request names a plate outside the body list.");
        var body = plates[index];
        ArgumentNullException.ThrowIfNull(body);
        return body;
    }

    private static int? ConflictingDirection((Vector3d Axis, int Joint)? prior, Vector3d axis) =>
        prior is { } previous && !AreParallel(previous.Axis, axis) ? previous.Joint : null;

    private static bool AreParallel(Vector3d first, Vector3d second) =>
        PlateContactQueries.GetBearing(first, second).Bearing is PlateFaceBearing.Same or PlateFaceBearing.Opposite;

    private static int? FindEarlierCut(List<(int Joint, Frame3d Frame, PlanarProfileRegion Outline)>? earlier,
        Frame3d frame, TabSlotJointTab[] proposed, double land, double tolerance, CancellationToken cancellationToken)
    {
        if (earlier is null || proposed.Length == 0)
            return null;
        foreach (var cut in earlier)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!AreParallel(frame.ZAxis, cut.Frame.ZAxis))
                continue;
            var outline = ProjectSlot(cut.Outline, cut.Frame, frame);
            foreach (var current in proposed)
            {
                if (!TryFindCutConflict([outline, current.SlotOutline], land, tolerance, out var conflict, cancellationToken))
                    throw new NotSupportedException("Clearance between two slot outlines could not be determined.");
                if (conflict.HasValue)
                    return cut.Joint;
            }
        }
        return null;
    }

    private static PlanarProfileRegion ProjectSlot(PlanarProfileRegion outline, Frame3d source, Frame3d target)
    {
        if (source == target)
            return outline;
        // Slots from this planner are simple polygons. Lift and project their vertices to compare opposite faces.
        var segments = outline.Outer.Segments;
        var points = new Point2d[segments.Length];
        for (var i = 0; i < segments.Length; i++)
        {
            var position = segments[i].Start;
            var uv = target.ToLocal(source.ToWorld(new Point3d(position.X, position.Y, 0)));
            points[i] = new(uv.X, uv.Y);
        }

        if (source.ZAxis.Dot(target.ZAxis) < 0)
            Array.Reverse(points);
        return MakeOutline(points);
    }

    private static long CountToolFaces(PlanarProfileRegion outline)
    {
        var count = 2L + outline.Outer.Segments.Length;
        foreach (var hole in outline.Holes.AsSpan())
            count += hole.Segments.Length;
        return count;
    }
}
