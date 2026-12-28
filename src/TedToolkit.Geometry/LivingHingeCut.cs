// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCraft doc/src/eval_living_hinge.rs::plate, plan, cut and tools,
// with doc/src/eval_cell_grid.rs::exact_reach and eval.rs::extrude_within_reach.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A living-hinge layout and its through-all cutting tool for a resolved set of solid plates.</summary>
public sealed class LivingHingeCut
{
    private readonly Frame3d _sketch;
    private const int MaximumCutSlots = 500;
    private const int SlowCutSlots = 200;
    private const double MaximumReach = 1e7;

    /// <summary>Gets the cuts and in-material measurements in hinge coordinates.</summary>
    public LivingHingePlan Plan { get; }

    /// <summary>Gets a single cutting body with one disconnected solid per slot in world coordinates.</summary>
    public Brep Tool { get; }

    /// <summary>Gets the distance from the sketch to each tool cap, in millimeters.</summary>
    public double Reach { get; }

    /// <summary>Gets the input indices of plates with faces neither parallel nor square to the sketch.</summary>
    public ImmutableArray<int> PlatesWithOtherFaces { get; }

    /// <summary>Gets whether the slot length is at most the bridge, preventing overlap between rows.</summary>
    public bool ShortSlots { get; }

    /// <summary>Gets how many cuts would run through an edge under the run-out policy when clipping stops short.</summary>
    public int SuppressedRunOuts { get; }

    /// <summary>Gets whether more than 200 slots need cutting.</summary>
    public bool SlowCut => Plan.Slots.Length > SlowCutSlots;

    private LivingHingeCut(Frame3d sketch, LivingHingePlan plan, Brep tool, double reach, ImmutableArray<int> other,
        bool shortSlots, int suppressedRunOuts)
    {
        _sketch = sketch;
        Plan = plan;
        Tool = tool;
        Reach = reach;
        PlatesWithOtherFaces = other;
        ShortSlots = shortSlots;
        SuppressedRunOuts = suppressedRunOuts;
    }

    /// <summary>Unites the projected plate material, fits the lattice and extrudes all cutters through the target set.</summary>
    /// <param name="plates">Solid targets already placed in world coordinates, in selection order.</param>
    /// <param name="sketch">Orthonormal sketch placement in world coordinates.</param>
    /// <param name="field">Closed field boundaries in sketch coordinates using even-odd fill.</param>
    /// <param name="spec">Slot dimensions and edge treatment.</param>
    /// <param name="angleRadians">Angle from sketch X towards sketch Y.</param>
    /// <param name="anchor">Optional center of slot zero in row zero in sketch coordinates.</param>
    /// <param name="cancellationToken">Cancels plate reading, planning and prism construction.</param>
    /// <returns>The plan and the tool for subtraction from each target.</returns>
    /// <remarks>Every target must have projected material. Overlapping footprints are counted once.
    /// The tool extends 2% plus one millimeter past the greatest absolute height of the target boxes
    /// above or below the sketch. Its volume includes the portions that run beyond the plate.</remarks>
    /// <exception cref="ArgumentException">The field, pattern, sketch or target set is invalid.</exception>
    /// <exception cref="InvalidOperationException">The pattern admits no cut, exceeds 500 slots or is outside the extrusion range.</exception>
    /// <exception cref="NotSupportedException">The geometry cannot be read or extruded.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static LivingHingeCut Create(ReadOnlySpan<Brep> plates, Frame3d sketch, ReadOnlySpan<PlanarProfileLoop> field,
        LivingHingeSpec? spec = null, double angleRadians = 0, Point2d? anchor = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (plates.IsEmpty)
            throw new ArgumentException("A living hinge requires at least one plate.", nameof(plates));
        spec ??= new();
        var other = ImmutableArray.CreateBuilder<int>();
        ImmutableArray<PlanarProfileRegion> material = [];
        var tolerance = 0d;
        for (var i = 0; i < plates.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ArgumentNullException.ThrowIfNull(plates[i]);
            var plate = plates[i].ReadLivingHingePlate(sketch, cancellationToken);
            if (plate.Regions.IsEmpty)
                throw new ArgumentException($"Plate {i} has no flat face parallel to the sketch.", nameof(plates));
            if (plate.Other > 0)
                other.Add(i);
            tolerance = Math.Max(tolerance, plate.Tolerance);
            material = i == 0 ? plate.Regions : PlanarProfileBoolean.Combine(material.AsSpan(), plate.Regions.AsSpan(),
                PlanarBooleanOperation.Union, tolerance, cancellationToken);
        }

        var loops = new List<PlanarProfileLoop>();
        foreach (var region in material)
        {
            loops.Add(region.Outer);
            if (!region.Holes.IsDefaultOrEmpty)
                loops.AddRange(region.Holes);
        }

        var outline = loops.ToArray();
        var plan = LivingHingePattern.Plan(field, outline, spec, angleRadians, anchor, cancellationToken);
        if (plan.Slots.IsEmpty)
            throw new InvalidOperationException("No slot fits in the selected area.");
        if (plan.Slots.Length > MaximumCutSlots)
            throw new InvalidOperationException($"A living hinge cuts at most {MaximumCutSlots} slots. The plan has {plan.Slots.Length}.");

        var suppressed = 0;
        if (spec.Clip != HingeClip.RunOut)
        {
            var through = LivingHingePattern.Plan(field, outline, spec with { Clip = HingeClip.RunOut },
                angleRadians, anchor, cancellationToken);
            suppressed = through.Slots.Count(s => s.Kind == HingeSlotKind.RunOut);
        }

        var reach = ThroughReach(plates, sketch, cancellationToken);
        var frame = LivingHingePattern.TurnFrame(sketch, angleRadians);
        var tools = new Brep[plan.Slots.Length];
        for (var i = 0; i < tools.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var profile = plan.Slots[i].ToRegion(spec.SlotWidth);
            tools[i] = BrepPrimitives.CreateProfilePrism(profile, frame, -reach, reach);
        }

        // The lattice already leaves a bridge between the slots. Join their distinct
        // shells into one tool without merging profiles or changing the slot order.
        cancellationToken.ThrowIfCancellationRequested();
        var tool = BrepStitcher.Compose(tools);
        cancellationToken.ThrowIfCancellationRequested();
        return new(sketch, plan, tool, reach, other.ToImmutable(), spec.SlotLength <= spec.Bridge, suppressed);
    }

    /// <summary>Subtracts the assembled tool from a uniform plate along the sketch normal.</summary>
    /// <param name="plate">Plate with matching parallel caps, fully spanned by this cutter.</param>
    /// <param name="cancellationToken">Cancels section certification, slot clipping and solid construction.</param>
    /// <returns>All remaining solids between the original cap levels, or an empty body if the tool removes all material.</returns>
    /// <remarks>The stock must have a convex polygonal or circular outline and separated circular bores.
    /// The cut can open onto the outline and may separate the stock. Apply to each target individually.
    /// A bevel, blind recess or slanted wall cannot be inferred from the plate's projected footprint.</remarks>
    /// <exception cref="ArgumentNullException">The plate is null.</exception>
    /// <exception cref="NotSupportedException">The stock is outside the supported prism class, the tool caps
    /// do not bracket it, or its planar difference cannot be made into a solid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep CutThroughPrism(Brep plate, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(plate);
        return plate.SubtractLivingHingeTool(_sketch, Tool, Reach, cancellationToken);
    }

    private static double ThroughReach(ReadOnlySpan<Brep> plates, Frame3d sketch, CancellationToken cancellationToken)
    {
        var far = 0d;
        foreach (var body in plates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var box = body.GetBounds(BrepBoundsMode.Tight);
            for (var mask = 0; mask < 8; mask++)
            {
                var point = new Point3d((mask & 1) == 0 ? box.Min.X : box.Max.X,
                    (mask & 2) == 0 ? box.Min.Y : box.Max.Y, (mask & 4) == 0 ? box.Min.Z : box.Max.Z);
                far = Math.Max(far, Math.Abs(point.OffsetFrom(sketch.Origin).Dot(sketch.ZAxis)));
            }
        }
        var reach = far * 1.02 + 1;
        if (!(reach < MaximumReach))
            throw new InvalidOperationException("The hinge extrusion must reach less than 10,000,000 mm from its sketch.");
        return reach;
    }
}

public sealed partial class Brep
{
    // The same uniform-wall and cap tests as TryGetPrismSection, without its
    // separate 0.001 mm³ volume-interval gate. Here the geometry is the result.
    internal Brep SubtractLivingHingeTool(Frame3d sketch, Brep tool, double reach, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!CanReadPrismTopology())
            throw new NotSupportedException("A living-hinge through cut requires one closed prismatic plate.");

        var size = Math.Max(1, GetBounds(BrepBoundsMode.Tight, 0).Size.Length);
        var proof = size * 1e-10;
        if (!double.IsFinite(size) ||
            ReadPrismGeometry(sketch, size, proof, cancellationToken) is not { } section)
            throw new NotSupportedException("The plate must have a constant section along the sketch normal.");
        var pairWork = section.PairWork;
        if (!HasSeparatedPrismMaterial(section.Region, section.Corridor * 16, ref pairWork))
            throw new NotSupportedException("The outline or bore spacing cannot be certified for a through cut.");
        if (!(section.Lower > -reach + section.Corridor && section.Upper < reach - section.Corridor))
            throw new NotSupportedException("Both ends of the tool must extend past the plate.");

        // Along each sketch normal the stock interval is contained in the tool
        // interval wherever a slot is present. Subtract the actual tool caps
        // together so each run-out is clipped against the same stock boundary.
        var apertures = tool.ReadLivingHingePlate(sketch, cancellationToken);
        var kept = PlanarProfileBoolean.Combine([section.Region], apertures.Regions.AsSpan(),
            PlanarBooleanOperation.Difference, 1e-7, cancellationToken);
        if (kept.IsEmpty)
            return CreateEmptyBody(Tolerance);
        var result = kept.Length == 1
            ? BrepPrimitives.CreateProfilePrism(kept[0], sketch, section.Lower, section.Upper)
            : BrepPrimitives.CreateCompoundProfilePrism(kept.AsSpan(), sketch, section.Lower, section.Upper, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return result;
    }
}
