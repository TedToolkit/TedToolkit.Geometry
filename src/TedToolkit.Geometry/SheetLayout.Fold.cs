// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the placement graph in solidcore/src/develop/fold.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    /// <summary>Places a developed sheet in space using the form of each seam and bend.</summary>
    /// <param name="sheet">The authored sheet from which the development was made.</param>
    /// <param name="development">The flat positions and connected groups of that development.</param>
    /// <param name="roots">One frame per component, applied to the first panel of that component.</param>
    /// <param name="cancellationToken">Cancels chart preparation and spatial placement.</param>
    /// <returns>The spatial panel frames, bend evaluators and closure residuals.</returns>
    /// <exception cref="ArgumentException">The roots, development or joint references do not describe the sheet.</exception>
    /// <exception cref="SheetPanelDevelopmentException">A panel has an invalid neutral chart.</exception>
    /// <exception cref="SheetRipException">A rip has invalid edge samples, curves, or lap.</exception>
    /// <exception cref="ArithmeticException">A spatial placement exceeds available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SheetFold Fold(SheetDefinition sheet, SheetDevelopment development, ReadOnlySpan<Frame3d> roots,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(sheet);
        ArgumentNullException.ThrowIfNull(development);
        cancellationToken.ThrowIfCancellationRequested();
        ValidateRule(sheet);
        var panels = sheet.Panels.IsDefault ? [] : sheet.Panels;
        var joints = sheet.Joints.IsDefault ? [] : sheet.Joints;
        var pieces = development.Pieces.IsDefault ? [] : development.Pieces;
        var flat = development.Placements.IsDefault ? [] : development.Placements;
        if (roots.Length != pieces.Length)
            throw new ArgumentException("A fold requires exactly one root frame per developed piece.", nameof(roots));
        if (flat.Length != panels.Length || panels.Length > MaximumPanels || joints.Length > MaximumJoints)
            throw new ArgumentException("The development's placements do not match the sheet.", nameof(development));

        var membership = ReadFoldMembership(pieces, panels.Length, cancellationToken);
        var charts = new SheetPanelChart[panels.Length];
        var middle = new double[panels.Length];
        for (var i = 0; i < panels.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var panel = panels[i] ?? throw new ArgumentException("The sheet contains a null panel.", nameof(sheet));
            charts[i] = new(panel.Surface, sheet.Thickness);
            var bounds = ReadBounds(panel.Region.Outer);
            middle[i] = bounds.IsInitial ? 0 : double.Lerp(bounds.Min.Y, bounds.Max.Y, .5);
        }

        var held = new SpatialJoint[joints.Length];
        var incident = new List<int>?[panels.Length];
        for (var i = 0; i < joints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var joint = joints[i];
            ValidateJoint(joint, i, panels, sheet.Thickness);
            if (joint.Connection is SheetConnection.Rip)
                continue;
            var a = joint.First;
            var b = joint.Second;
            if (membership[a.Panel] != membership[b.Panel])
                throw new ArgumentException("A connected joint crosses two developed pieces.", nameof(development));
            if (!charts[a.Panel].TryGetSpatialAnchor(a.Origin, a.Direction, out var first) ||
                !charts[b.Panel].TryGetSpatialAnchor(b.Origin, b.Direction, out var second))
                throw JointError(i, "does not define two spatial anchor frames");
            var cross = joint.Connection is SheetConnection.Bend bend
                ? BendWrap.Create(bend, sheet.Thickness, sheet.KFactor).Across(bend.AngleRadians)
                : Frame3d.Identity;
            held[i] = new(first, second, cross);
            (incident[a.Panel] ??= []).Add(i);
            (incident[b.Panel] ??= []).Add(i);
        }

        var frames = new Frame3d?[panels.Length];
        var followed = new bool[joints.Length];
        for (var piece = 0; piece < pieces.Length; piece++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var root = roots[piece];
            if (!root.Origin.IsFinite || !root.IsValid())
                throw new ArgumentException("A fold root must be a finite orthonormal frame.", nameof(roots));
            var start = pieces[piece][0];
            frames[start] = root;
            var queue = new Queue<int>();
            queue.Enqueue(start);
            while (queue.TryDequeue(out var panel))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (incident[panel] is not { } edges)
                    continue;
                foreach (var index in edges)
                {
                    var joint = joints[index];
                    var forward = joint.First.Panel == panel;
                    var other = forward ? joint.Second.Panel : joint.First.Panel;
                    if (frames[other].HasValue)
                        continue;
                    var frame = held[index].Carry(frames[panel]!.Value, forward);
                    if (!frame.Origin.IsFinite)
                        throw new ArithmeticException("A folded panel frame exceeds available precision.");
                    frames[other] = frame;
                    followed[index] = true;
                    queue.Enqueue(other);
                }
            }
        }
        if (frames.Any(frame => !frame.HasValue))
            throw new ArgumentException("A developed piece contains a panel that its root cannot reach.", nameof(development));
        var placed = frames.Select(frame => frame!.Value).ToImmutableArray();

        var loops = ImmutableArray.CreateBuilder<SheetJointMismatch>();
        var bends = ImmutableArray.CreateBuilder<FoldedSheetBend?>(joints.Length);
        for (var i = 0; i < joints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var joint = joints[i];
            if (joint.Connection is SheetConnection.Rip)
            {
                bends.Add(null);
                continue;
            }
            var pair = held[i];
            var first = placed[joint.First.Panel];
            if (!followed[i])
            {
                var measured = placed[joint.Second.Panel];
                var predicted = pair.Carry(first, fromFirst: true);
                var point = pair.Second.Origin;
                var distance = measured.ToWorld(point).OffsetFrom(predicted.ToWorld(point)).Length;
                var trace = measured.XAxis.Dot(predicted.XAxis) + measured.YAxis.Dot(predicted.YAxis) +
                    measured.ZAxis.Dot(predicted.ZAxis);
                loops.Add(new(i, distance, Math.Acos(Math.Clamp((trace - 1) / 2, -1, 1))));
            }
            FoldedSheetBend? folded = null;
            if (joint.Connection is SheetConnection.Bend bend)
            {
                var placement = flat[joint.First.Panel];
                if (!RigidTransform2d.TryNormalize(placement.Transform(joint.First.Direction), out var direction))
                    throw JointError(i, "does not define a flat bend direction");
                folded = new(pair.First.Then(first), BendWrap.Create(bend, sheet.Thickness, sheet.KFactor),
                    bend.AngleRadians, placement.Transform(joint.First.Origin), direction);
            }
            bends.Add(folded);
        }
        return new(placed, bends.MoveToImmutable(), loops.ToImmutable(), flat, charts, middle);
    }

    private static int[] ReadFoldMembership(ImmutableArray<ImmutableArray<int>> pieces, int count, CancellationToken cancellationToken)
    {
        var membership = new int[count];
        Array.Fill(membership, -1);
        for (var i = 0; i < pieces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (pieces[i].IsDefaultOrEmpty)
                throw new ArgumentException("A developed piece must contain a root panel.", "development");
            foreach (var panel in pieces[i])
            {
                if ((uint)panel >= count || membership[panel] >= 0)
                    throw new ArgumentException("Each panel must belong to one developed piece.", "development");
                membership[panel] = i;
            }
        }
        if (membership.Contains(-1))
            throw new ArgumentException("Every sheet panel must appear in the development.", "development");
        return membership;
    }

    private readonly record struct SpatialJoint(Frame3d First, Frame3d Second, Frame3d Across)
    {
        internal Frame3d Carry(Frame3d pose, bool fromFirst) => fromFirst
            ? Second.Inverse().Then(Across).Then(First).Then(pose)
            : First.Inverse().Then(Across.Inverse()).Then(Second).Then(pose);
    }
}
