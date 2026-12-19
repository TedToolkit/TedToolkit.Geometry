// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sheet, joint and flat pattern types in solidcore/src/develop/{sheet,flat}.rs.
// The obround relief follows crates/feature-sheet-metal/src/data.rs::Relief.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A sheet with panel geometry, connections, and cuts drawn in flat panel charts.</summary>
/// <param name="Thickness">The positive material thickness.</param>
/// <param name="KFactor">The neutral bend location from the inside face as a fraction of thickness.</param>
/// <param name="Panels">The authored panels, indexed by the joints and cuts.</param>
/// <param name="Joints">The ordered connections between panels.</param>
/// <param name="Cuts">The cuts authored in their panels' neutral flat charts.</param>
public sealed record SheetDefinition(double Thickness, double KFactor, ImmutableArray<SheetPanel> Panels,
    ImmutableArray<SheetJoint> Joints = default, ImmutableArray<SheetPanelCut> Cuts = default)
{
    /// <summary>Gets the reliefs at corners shared by bend zones.</summary>
    public ImmutableArray<SheetCornerRelief> Corners { get; init; } = [];
}

/// <summary>A named plate or roll carrying material in its authored parameters.</summary>
/// <param name="Name">The ordinal tiebreaker for layout when two panels have equal material area.</param>
/// <param name="Surface">The authored surface chart.</param>
/// <param name="Region">The panel's material boundary and holes.</param>
public sealed record SheetPanel(string Name, SheetPanelSurface Surface, PlanarProfileRegion Region);

/// <summary>A line on a panel where a joint is attached.</summary>
/// <param name="Panel">The panel index.</param>
/// <param name="Origin">The anchor origin in the authored chart.</param>
/// <param name="Direction">The unit anchor direction in the authored chart.</param>
public readonly record struct SheetJointAnchor(int Panel, Point2d Origin, Vector2d Direction);

/// <summary>A connection between two oriented panel anchors.</summary>
/// <param name="First">The anchor whose material lies on the left of its direction.</param>
/// <param name="Second">The corresponding anchor on the other panel.</param>
/// <param name="Connection">The geometry between the anchors.</param>
public sealed record SheetJoint(SheetJointAnchor First, SheetJointAnchor Second, SheetConnection Connection);

/// <summary>Describes how the sheet continues across a joint.</summary>
public abstract record SheetConnection
{
    private SheetConnection() { }

    /// <summary>A tangent continuation without a bend zone.</summary>
    public sealed record Seam : SheetConnection;

    /// <summary>Separates the panels along their shared edge, with optional cutback on either side.</summary>
    /// <param name="FirstEdge">Corresponding edge samples in the first panel's authored chart.</param>
    /// <param name="SecondEdge">Corresponding edge samples in the second panel's authored chart.</param>
    /// <param name="TurnsRadians">The signed turn toward the material at each sample.</param>
    /// <param name="Lap">The cutback rule for both sides.</param>
    public sealed record Rip(ImmutableArray<Point2d> FirstEdge, ImmutableArray<Point2d> SecondEdge,
        ImmutableArray<double> TurnsRadians, SheetRipLap Lap) : SheetConnection
    {
        /// <summary>Gets optional exact segments in the first chart, in sample traversal order.</summary>
        public ImmutableArray<PlanarProfileSegment> FirstCurves { get; init; } = [];

        /// <summary>Gets optional exact segments in the second chart, in sample traversal order.</summary>
        public ImmutableArray<PlanarProfileSegment> SecondCurves { get; init; } = [];
    }

    /// <summary>A bend with ordered ends along its two tangents and optional end reliefs.</summary>
    /// <param name="AngleRadians">The positive angle through which the sheet turns, at most π.</param>
    /// <param name="InsideRadius">The finite nonnegative radius of the inside of the bend.</param>
    /// <param name="TowardMaterial">Whether the bend turns toward the chart's material side.</param>
    /// <param name="Datum">Whether the anchors mark the virtual sharp or the tangents.</param>
    /// <param name="Near">The bend limits along the first panel's tangent.</param>
    /// <param name="Far">The bend limits along the second panel's tangent.</param>
    public sealed record Bend(double AngleRadians, double InsideRadius, bool TowardMaterial, SheetBendDatum Datum,
        SheetBendEnds Near, SheetBendEnds Far) : SheetConnection
    {
        /// <summary>Gets which material is kept beyond the ends on the first panel.</summary>
        public SheetBendTail FirstTail { get; init; }
        /// <summary>Gets which material is kept beyond the ends on the second panel.</summary>
        public SheetBendTail SecondTail { get; init; }
        /// <summary>Gets the relief at the start along the bend.</summary>
        public SheetBendRelief? StartRelief { get; init; }
        /// <summary>Gets the relief at the end along the bend.</summary>
        public SheetBendRelief? EndRelief { get; init; }

        /// <summary>Returns the length of the bend arc on the neutral surface.</summary>
        public double GetAllowance(double thickness, double kFactor) => AngleRadians * (InsideRadius + kFactor * thickness);

        /// <summary>Returns the distance between the anchor and its tangent line.</summary>
        public double GetSetback(double thickness) => Datum == SheetBendDatum.Tangent ? 0 :
            (InsideRadius + (TowardMaterial ? thickness : 0)) * Math.Tan(.5 * AngleRadians);
    }
}

/// <summary>The line represented by a bend anchor.</summary>
public enum SheetBendDatum
{
    /// <summary>The virtual intersection of the two panel supports.</summary>
    Sharp,
    /// <summary>The tangent where flat panel material meets the bend.</summary>
    Tangent,
}

/// <summary>Controls how panel material extends along a joint beyond the bend's ends.</summary>
public enum SheetBendTail
{
    /// <summary>Keep the panel's own outline beyond the zone.</summary>
    Keep,
    /// <summary>Trim back to the tangent line beyond the zone.</summary>
    Trim,
}

/// <summary>The ordered positions along one tangent at which the bend starts and ends.</summary>
public readonly record struct SheetBendEnds(double Start, double End);

/// <summary>Specifies the material cut at one end of a bend zone.</summary>
public abstract record SheetBendRelief
{
    private SheetBendRelief() { }

    /// <summary>Extends the adjacent panel trims to their tangent lines beyond the end.</summary>
    public sealed record Notch : SheetBendRelief;

    /// <summary>Follows the panels' straight or curved outlines into the bend, including sides of holes.</summary>
    /// <remarks>At a virtual sharp, the two sides follow the neutral arc to the middle of the bend.
    /// A missing outline crossing or a bend without a setback gives a straight end.</remarks>
    public sealed record Outline : SheetBendRelief;

    /// <summary>Cut a slot along the bend past its end, where panel material extends into the bend band.</summary>
    /// <param name="Width">The extent along the joint. A nonpositive width can report an unrelieved end.</param>
    /// <param name="Depth">The distance into the panel from its tangent line.</param>
    public sealed record Slot(double Width, double Depth) : SheetBendRelief;

    /// <summary>Cut a slot with a semicircular inner end where the slot has room for it.</summary>
    /// <param name="Width">The extent along the joint. A nonpositive width can report an unrelieved end.</param>
    /// <param name="Depth">The distance from the tangent line to the deepest point of the rounded end.</param>
    public sealed record Obround(double Width, double Depth) : SheetBendRelief;

    /// <summary>Shapes the bend end against a spatial plane in the first anchor's frame.</summary>
    /// <param name="Normal">The unit normal toward the bend side, in the frame with X along the joint and Y into the material.</param>
    /// <param name="Offset">The plane's signed coordinate along its normal.</param>
    public sealed record Tear(Vector3d Normal, double Offset) : SheetBendRelief;
}

/// <summary>The relief geometry at the meeting of two bend zones.</summary>
public enum SheetCornerReliefKind
{
    /// <summary>The bends' own notched ends supply the relief.</summary>
    Notch,
    /// <summary>The bends' own torn ends supply the relief.</summary>
    Tear,
    /// <summary>A round cut at the intersection of the bend centerlines.</summary>
    Round,
    /// <summary>A four-sided cut whose sides run along the bends.</summary>
    Square,
}

/// <summary>A corner between two indexed joints and the size of its relief across the bend lines.</summary>
public readonly record struct SheetCornerRelief(int FirstJoint, int SecondJoint, SheetCornerReliefKind Kind, double Size);

/// <summary>A requested slot with no positive width where material extends past a bend end.</summary>
public readonly record struct UnrelievedSheetEnd(int Joint, int Panel, double Along);

/// <summary>A prescribed location of a panel's neutral chart in the flat sheet.</summary>
public readonly record struct SheetPanelPlacement(int Panel, RigidTransform2d Transform);

/// <summary>A cut drawn in a panel's neutral chart and carried through the flat sheet.</summary>
public sealed record SheetPanelCut(int Panel, PlanarProfileRegion Region);

/// <summary>A bend region with its near and far tangent segments in the flat sheet.</summary>
public sealed record DevelopedSheetBend(int Joint, int FirstPanel, int SecondPanel, PlanarProfileRegion Region,
    ProfileLine Near, ProfileLine Far);

/// <summary>A region to remove from a panel at a bend, together with its tangent line extent.</summary>
public sealed record DevelopedSheetTrim(int Panel, int Joint, PlanarProfileRegion Region, ProfileLine Tangent);

/// <summary>The difference in position and angle at an additional joint closing a loop.</summary>
public readonly record struct SheetJointMismatch(int Joint, double Distance, double AngleRadians);

/// <summary>The geometry and source relationships of a developed sheet.</summary>
/// <param name="Placements">One rigid transform per input panel, in input order.</param>
/// <param name="Panels">One flat panel per input panel, with a null slot for a panel without material.</param>
/// <param name="Pieces">The connected panel groups, each in breadth-first placement order.</param>
/// <param name="Bends">The flat bend zones and their tangents.</param>
/// <param name="Trims">The panel regions to remove around bend zones.</param>
/// <param name="LoopMismatches">The closure residuals of joints beyond the placement tree.</param>
/// <param name="Cuts">The authored cuts carried into the flat sheet.</param>
public sealed record SheetDevelopment(ImmutableArray<RigidTransform2d> Placements, ImmutableArray<DevelopedSheetPanel?> Panels,
    ImmutableArray<ImmutableArray<int>> Pieces, ImmutableArray<DevelopedSheetBend> Bends, ImmutableArray<DevelopedSheetTrim> Trims,
    ImmutableArray<SheetJointMismatch> LoopMismatches, ImmutableArray<PlanarProfileRegion> Cuts)
{
    /// <summary>Gets the panel ends where a requested slot left material unrelieved.</summary>
    public ImmutableArray<UnrelievedSheetEnd> Unrelieved { get; init; } = [];
}
