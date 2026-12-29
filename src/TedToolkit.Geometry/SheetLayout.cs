// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the connected layout and component packing in solidcore/src/develop/layout.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Places the neutral charts of connected sheet panels in one flat frame.</summary>
public static partial class SheetLayout
{
    private const int MaximumPanels = 10_000;
    private const int MaximumJoints = 20_000;

    /// <summary>Develops panels joined by seams or bends, including reliefs and rips.</summary>
    /// <param name="sheet">The authored panel regions, joints and flat cuts.</param>
    /// <param name="anchors">Prescribed panel placements in the flat frame.</param>
    /// <param name="cancellationToken">Cancels flattening, graph placement, and bend trimming.</param>
    /// <returns>The flat pattern and its panel, bend and cut relationships.</returns>
    /// <remarks>The largest anchored panel starts each anchored piece. Unanchored pieces start from their
    /// largest panel and are laid out beside the fixed pieces. Joints that close a loop report their residuals.</remarks>
    /// <exception cref="ArgumentException">A sheet reference, joint, or input limit is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The thickness or K-factor is invalid.</exception>
    /// <exception cref="SheetPanelDevelopmentException">An authored panel cannot be developed.</exception>
    /// <exception cref="SheetTornEndException">A torn end cannot be followed within the allowed spline error.</exception>
    /// <exception cref="SheetOutlineEndException">An outline turns back before the sharp or cannot be fitted to the bend.</exception>
    /// <exception cref="NotSupportedException">An outline relief needs to follow a curved panel edge.</exception>
    /// <exception cref="SheetRipException">A rip is invalid or cannot replace its panel boundary.</exception>
    /// <exception cref="ArithmeticException">A flat position or bend extent exceeds available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SheetDevelopment Develop(SheetDefinition sheet, ReadOnlySpan<SheetPanelPlacement> anchors = default,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(sheet);
        cancellationToken.ThrowIfCancellationRequested();
        var panels = sheet.Panels.IsDefault ? [] : sheet.Panels;
        var joints = sheet.Joints.IsDefault ? [] : sheet.Joints;
        if (panels.Length > MaximumPanels || joints.Length > MaximumJoints)
            throw new ArgumentException("A sheet supports at most 10,000 panels and 20,000 joints.", nameof(sheet));
        ValidateRule(sheet);

        var fixedPoses = new Dictionary<int, RigidTransform2d>();
        foreach (var anchor in anchors)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)anchor.Panel >= panels.Length)
                throw new ArgumentException("An anchor names a panel outside the sheet.", nameof(anchors));
            fixedPoses.TryAdd(anchor.Panel, anchor.Transform);
        }
        for (var i = 0; i < joints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ValidateJoint(joints[i], i, panels, sheet.Thickness);
        }

        var charts = new SheetPanelChart[panels.Length];
        var flat = new DevelopedSheetPanel[panels.Length];
        var areas = new double[panels.Length];
        var bounds = new Bounds2d[panels.Length];
        for (var i = 0; i < panels.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var panel = panels[i] ?? throw new ArgumentException("The sheet contains a null panel.", nameof(sheet));
            charts[i] = new(panel.Surface, sheet.Thickness);
            flat[i] = charts[i].Develop(panel.Region, cancellationToken);
            var region = flat[i].Region;
            areas[i] = Math.Abs(region.Outer.GetSignedArea().Value) - region.Holes.Sum(h => Math.Abs(h.GetSignedArea().Value));
            bounds[i] = ReadBounds(region.Outer);
        }
        var connections = new NeutralJoint[joints.Length];
        var incident = new List<int>?[panels.Length];
        for (var i = 0; i < joints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var joint = joints[i];
            var first = Flatten(joint.First, i);
            var second = Flatten(joint.Second, i);
            var offset = joint.Connection is SheetConnection.Bend bend
                ? bend.GetAllowance(sheet.Thickness, sheet.KFactor) - 2 * bend.GetSetback(sheet.Thickness)
                : 0;
            if (!double.IsFinite(offset))
                throw new ArithmeticException("The bend anchor offset exceeds available precision.");
            connections[i] = new(first, second, offset);
            if (joint.Connection is SheetConnection.Rip)
                continue;
            (incident[first.Panel] ??= []).Add(i);
            (incident[second.Panel] ??= []).Add(i);
        }

        var placements = new RigidTransform2d?[panels.Length];
        var followed = new bool[joints.Length];
        var pieces = ImmutableArray.CreateBuilder<ImmutableArray<int>>();
        foreach (var start in Order(fixedPoses.Keys))
            if (!placements[start].HasValue)
                PlacePiece(start, fixedPoses[start]);
        var held = Math.Max(1, pieces.Count);
        foreach (var start in Order(Enumerable.Range(0, panels.Length)))
            if (!placements[start].HasValue)
                PlacePiece(start, RigidTransform2d.Identity);

        PackPieces();
        var outputPanels = ImmutableArray.CreateBuilder<DevelopedSheetPanel?>(panels.Length);
        var outputPoses = ImmutableArray.CreateBuilder<RigidTransform2d>(panels.Length);
        for (var i = 0; i < panels.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var placement = placements[i]!.Value;
            outputPoses.Add(placement);
            outputPanels.Add(flat[i].Region.Outer.Segments.IsEmpty ? null : flat[i] with { Region = placement.Transform(flat[i].Region) });
        }
        var bends = ImmutableArray.CreateBuilder<DevelopedSheetBend>();
        var trims = ImmutableArray.CreateBuilder<DevelopedSheetTrim>();
        var mismatches = ImmutableArray.CreateBuilder<SheetJointMismatch>();
        var unrelieved = ImmutableArray.CreateBuilder<UnrelievedSheetEnd>();
        var ripSides = new List<RipSide>?[panels.Length];
        for (var i = 0; i < joints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (joints[i].Connection is SheetConnection.Rip rip)
            {
                AddRipSides(i, joints[i], rip, charts, outputPoses, ripSides, cancellationToken);
                continue;
            }
            var edge = connections[i];
            var from = JointFrame.FromFirst(edge, outputPoses[edge.First.Panel]);
            var secondPose = outputPoses[edge.Second.Panel];
            if (!followed[i])
            {
                var predicted = Align(edge.Second, from.At(0, edge.Offset), from.Along, i);
                mismatches.Add(new(i, secondPose.Transform(edge.Second.Origin).DistanceTo(predicted.Transform(edge.Second.Origin)),
                    Math.Abs(predicted.Inverse().Then(secondPose).AngleRadians)));
            }
            if (joints[i].Connection is SheetConnection.Bend bend)
                AddBend(i, sheet, edge, bend, from, flat, outputPanels, bounds, bends, trims, unrelieved, cancellationToken);
        }
        for (var i = 0; i < panels.Length; i++)
            if (outputPanels[i] is { } outputPanel && ripSides[i] is { } sides)
                outputPanels[i] = CutRips(outputPanel, sides, cancellationToken);

        var cuts = ImmutableArray.CreateBuilder<PlanarProfileRegion>();
        if (!sheet.Corners.IsDefaultOrEmpty)
        {
            var zones = bends.ToDictionary(zone => zone.Joint);
            foreach (var corner in sheet.Corners)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (zones.TryGetValue(corner.FirstJoint, out var first) && zones.TryGetValue(corner.SecondJoint, out var second) &&
                    ReadCornerCut(corner, first, second) is { } region)
                    cuts.Add(region);
            }
        }
        if (!sheet.Cuts.IsDefault)
            foreach (var cut in sheet.Cuts)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if ((uint)cut.Panel >= panels.Length)
                    throw new ArgumentException("A cut names a panel outside the sheet.", nameof(sheet));
                cuts.Add(outputPoses[cut.Panel].Transform(cut.Region));
            }
        return new(outputPoses.MoveToImmutable(), outputPanels.MoveToImmutable(), pieces.ToImmutable(), bends.ToImmutable(),
            trims.ToImmutable(), mismatches.ToImmutable(), cuts.ToImmutable()) { Unrelieved = unrelieved.ToImmutable() };

        IEnumerable<int> Order(IEnumerable<int> indices) => indices.OrderByDescending(i => areas[i])
            .ThenBy(i => panels[i].Name, StringComparer.Ordinal);

        SheetJointAnchor Flatten(SheetJointAnchor anchor, int joint)
        {
            var chart = charts[anchor.Panel];
            if (!chart.TryFlattenDirection(anchor.Origin, anchor.Direction, out var direction))
                throw JointError(joint, "has no direction on the neutral chart");
            return anchor with { Origin = chart.FlattenPoint(anchor.Origin), Direction = direction };
        }

        void PlacePiece(int start, RigidTransform2d pose)
        {
            var piece = ImmutableArray.CreateBuilder<int>();
            var queue = new Queue<int>();
            Add(start, pose);
            while (queue.TryDequeue(out var panel))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var placement = placements[panel]!.Value;
                if (incident[panel] is not { } neighbors)
                    continue;
                foreach (var jointIndex in neighbors)
                {
                    var edge = connections[jointIndex];
                    var forward = edge.First.Panel == panel;
                    var source = forward ? edge.First : edge.Second;
                    var target = forward ? edge.Second : edge.First;
                    if (placements[target.Panel].HasValue)
                        continue;
                    var along = placement.Transform(source.Direction);
                    if (!RigidTransform2d.TryNormalize(along, out along))
                        throw JointError(jointIndex, "has no flat direction");
                    var point = placement.Transform(source.Origin).Along(RightOf(along), forward ? edge.Offset : -edge.Offset);
                    Add(target.Panel, Align(target, point, along, jointIndex));
                    followed[jointIndex] = true;
                }
            }
            pieces.Add(piece.ToImmutable());

            void Add(int panel, RigidTransform2d transform)
            {
                placements[panel] = transform;
                piece.Add(panel);
                queue.Enqueue(panel);
            }
        }

        void PackPieces()
        {
            var boxes = new Bounds2d[pieces.Count];
            var fixedBounds = Bounds2d.Empty;
            for (var i = 0; i < pieces.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var p in pieces[i])
                    if (!bounds[p].IsInitial)
                        boxes[i] = boxes[i].Union(ReadBounds(placements[p]!.Value.Transform(flat[p].Region.Outer)));
                if (i < held && !boxes[i].IsInitial)
                    fixedBounds = fixedBounds.Union(boxes[i]);
            }
            if (fixedBounds.IsInitial)
                return;
            var gap = Math.Max(10 * sheet.Thickness, 5);
            var x = fixedBounds.Max.X + gap;
            for (var i = held; i < pieces.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var box = boxes[i];
                if (box.IsInitial)
                    continue;
                var shift = RigidTransform2d.Create(0, new(x - box.Min.X, fixedBounds.Min.Y - box.Min.Y));
                foreach (var p in pieces[i])
                    placements[p] = placements[p]!.Value.Then(shift);
                x += box.Width + gap;
            }
        }
    }

    private static void ValidateRule(SheetDefinition sheet)
    {
        if (!(sheet.Thickness > 0 && double.IsFinite(sheet.Thickness)))
            throw new ArgumentOutOfRangeException(nameof(sheet), "The sheet thickness must be positive and finite.");
        if (!(sheet.KFactor >= 0 && sheet.KFactor <= 1))
            throw new ArgumentOutOfRangeException(nameof(sheet), "The sheet K-factor must be between zero and one.");
    }

    private static void ValidateJoint(SheetJoint joint, int index, ImmutableArray<SheetPanel> panels, double thickness)
    {
        if (joint is null)
            throw JointError(index, "is missing");
        foreach (var anchor in new[] { joint.First, joint.Second })
        {
            if ((uint)anchor.Panel >= panels.Length)
                throw JointError(index, "names a panel outside the sheet");
            if (!double.IsFinite(anchor.Origin.X) || !double.IsFinite(anchor.Origin.Y) ||
                !(Math.Abs(double.Hypot(anchor.Direction.X, anchor.Direction.Y) - 1) <= 1e-9))
                throw JointError(index, "requires finite origins and unit directions");
        }
        if (joint.Connection is SheetConnection.Rip rip)
        {
            ValidateRip(rip, index);
            return;
        }
        if (joint.First.Panel == joint.Second.Panel)
            throw JointError(index, "must connect different panels");
        if (joint.Connection is SheetConnection.Seam)
            return;
        if (joint.Connection is not SheetConnection.Bend bend)
            throw JointError(index, "has no supported connection");
        if (!(bend.AngleRadians > 0 && bend.AngleRadians <= Math.PI &&
            bend.InsideRadius >= 0 && double.IsFinite(bend.InsideRadius)) || !Enum.IsDefined(bend.Datum))
            throw JointError(index, "has an invalid bend angle, radius, or datum");
        if (bend.Datum == SheetBendDatum.Sharp && !(bend.AngleRadians < Math.PI && double.IsFinite(bend.GetSetback(thickness))))
            throw JointError(index, "cannot locate the virtual sharp");
        if (!(double.IsFinite(bend.Near.Start) && double.IsFinite(bend.Near.End) &&
            double.IsFinite(bend.Far.Start) && double.IsFinite(bend.Far.End)) ||
            !Enum.IsDefined(bend.FirstTail) || !Enum.IsDefined(bend.SecondTail))
            throw JointError(index, "has invalid bend ends or tails");
        if (panels[joint.First.Panel]?.Surface is not SheetPanelSurface.Plane ||
            panels[joint.Second.Panel]?.Surface is not SheetPanelSurface.Plane)
            throw JointError(index, "requires planar panels on both sides of a bend");
    }

    private static RigidTransform2d Align(SheetJointAnchor anchor, Point2d target, Vector2d direction, int joint) =>
        RigidTransform2d.TryAlign(anchor.Origin, anchor.Direction, target, direction, out var motion) ? motion :
            throw JointError(joint, "cannot align its flat anchors");

    private static ArgumentException JointError(int index, string reason) => new($"Sheet joint {index} {reason}.", "sheet");

    private static Vector2d RightOf(Vector2d direction) => new(direction.Y, -direction.X);

    private static Bounds2d ReadBounds(PlanarProfileLoop loop)
    {
        var bounds = Bounds2d.Empty;
        foreach (var segment in loop.Segments)
        {
            bounds = bounds.Include(segment.Start).Include(segment.End);
            switch (segment)
            {
                case ProfileArc arc:
                    bounds = bounds.Union(CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians).GetBounds());
                    break;
                case ProfileConic conic:
                    bounds = bounds.Include(conic.Apex);
                    break;
                case ProfileBezier bezier:
                    foreach (var control in bezier.Controls)
                        bounds = bounds.Include(control);
                    break;
            }
        }
        return bounds;
    }

    private readonly record struct NeutralJoint(SheetJointAnchor First, SheetJointAnchor Second, double Offset);

    private readonly record struct JointFrame(Point2d Origin, Vector2d Along)
    {
        internal Vector2d Across => RightOf(Along);

        internal static JointFrame FromFirst(NeutralJoint joint, RigidTransform2d pose)
        {
            var direction = pose.Transform(joint.First.Direction);
            RigidTransform2d.TryNormalize(direction, out var unit);
            return new(pose.Transform(joint.First.Origin), unit);
        }

        internal Point2d At(double along, double across) => Origin.Along(Along, along).Along(Across, across);

        internal Point2d Parameters(Point2d point)
        {
            var relative = point.OffsetFrom(Origin);
            return new(relative.Dot(Along), relative.Dot(Across));
        }
    }
}
