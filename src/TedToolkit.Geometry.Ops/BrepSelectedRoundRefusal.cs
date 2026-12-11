// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the selected edge refusal cases in solidcore-ops/src/blend.rs::refused.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents a proved reason why a selected round was refused.</summary>
public abstract record BrepSelectedRoundRefusal
{
    private BrepSelectedRoundRefusal()
    {
    }

    /// <summary>Represents a selected radius smaller than the proved construction minimum.</summary>
    /// <param name="Details">The input edge, turn in radians, effective tolerance, and smallest radius in model units.</param>
    public sealed record RoundTooSmall(BrepRoundTooSmallRefusal Details) : BrepSelectedRoundRefusal;

    /// <summary>Represents a selected edge with no blend for the stated reason.</summary>
    /// <param name="Edge">The edge ID in the input record.</param>
    /// <param name="Reason">The proved cause of the refusal.</param>
    public sealed record NotBlendable(BrepEdgeId Edge, BrepSelectedRoundUnblendableReason Reason) : BrepSelectedRoundRefusal;

    /// <summary>Represents overlap between two equal-radius round bands on a shared rectangular support face.</summary>
    /// <param name="FirstEdge">The first selected edge ID in the input record.</param>
    /// <param name="SecondEdge">The second selected edge ID in the input record.</param>
    /// <param name="SharedFace">The shared support face ID in the input record.</param>
    /// <param name="EdgeMidpoint">The first selected edge's midpoint, in model units.</param>
    /// <param name="FacePoint">An interior point of the shared support face, in model units.</param>
    /// <param name="ContactRadius">The common radius at first band contact, in model units. Construction may require a smaller radius.</param>
    public sealed record BandsOverlap(BrepEdgeId FirstEdge, BrepEdgeId SecondEdge, BrepFaceId SharedFace,
        Coordinate3 EdgeMidpoint, Coordinate3 FacePoint, double ContactRadius) : BrepSelectedRoundRefusal;

    /// <summary>Represents a floor round whose contact rail lies beyond its closed pocket wall.</summary>
    /// <param name="Floor">The floor face ID in the input record.</param>
    /// <param name="Wall">An input wall face that the requested rail would pass beyond.</param>
    /// <param name="Opening">The input face containing the pocket rim.</param>
    /// <param name="WallHeight">The distance between the floor and rim support planes in model units.</param>
    public sealed record RailLeavesFace(BrepFaceId Floor, BrepFaceId Wall, BrepFaceId Opening,
        double WallHeight) : BrepSelectedRoundRefusal;

    /// <summary>Represents a concave prism round whose contact rail extends beyond a rectangular support face.</summary>
    /// <param name="Edge">The selected edge ID in the input record.</param>
    /// <param name="Support">The input support at the contact limit. Equal widths use the lower face ID.</param>
    /// <param name="EdgeMidpoint">The midpoint of the selected edge, in model units.</param>
    /// <param name="ContactRadius">The radius at which the rail first reaches the support boundary, in model units.</param>
    public sealed record ConcavePrismRailLeavesFace(BrepEdgeId Edge, BrepFaceId Support, Coordinate3 EdgeMidpoint,
        double ContactRadius) : BrepSelectedRoundRefusal;

    /// <summary>Represents an equal-radius box corner round that consumes a selected edge's entire remaining length.</summary>
    /// <param name="Edge">The first exhausted edge in the supplied selection order.</param>
    /// <param name="EdgeMidpoint">The midpoint of that edge, in model units.</param>
    /// <param name="FitRadius">A positive retry radius after subtracting the margin from the edge's stored tolerance, in model units.</param>
    public sealed record CornersTakeWholeEdge(BrepEdgeId Edge, Coordinate3 EdgeMidpoint, double FitRadius) : BrepSelectedRoundRefusal;

    /// <summary>Represents a round that would open the wall of a rectangular hollow solid.</summary>
    /// <param name="Edge">The selected exterior edge ID in the input record.</param>
    /// <param name="FitRadius">A positive radius in model units that clears the hollow after reserving the fit margin.</param>
    public sealed record BreaksThrough(BrepEdgeId Edge, double FitRadius) : BrepSelectedRoundRefusal;

    /// <summary>Represents a round that would split a solid by consuming the bridge above an opening.</summary>
    /// <param name="Edge">The selected exterior edge ID in the input record.</param>
    /// <param name="FitRadius">A positive retry radius in model units that keeps material above the opening after the fit margin.</param>
    public sealed record CutsThePart(BrepEdgeId Edge, double FitRadius) : BrepSelectedRoundRefusal;

    /// <summary>Represents a round whose rolling ball has no section between the ends of its selected edge.</summary>
    /// <param name="Edge">The selected edge ID in the input record.</param>
    /// <param name="End">The end beyond which the rolling ball lies, in model coordinates.</param>
    /// <param name="FitRadius">A positive analytic retry radius verified to have a section before the authored end, in model units.</param>
    /// <param name="OffsetCollapses">Whether the requested radius also collapses the cylindrical offset onto its axis.</param>
    public sealed record BallPastEnd(BrepEdgeId Edge, Coordinate3 End, double FitRadius, bool OffsetCollapses) : BrepSelectedRoundRefusal;

    /// <summary>Represents a pair of separate round ends whose rails extend beyond the opening rims.</summary>
    /// <param name="Edge">The first limiting selected edge in the input body's edge order.</param>
    /// <param name="EdgeMidpoint">The point at the middle of the limiting edge's authored interval.</param>
    /// <param name="FitRadius">The exact common retry radius in model units, verified on the same stock.</param>
    public sealed record SeparateEndRailLeavesFace(BrepEdgeId Edge, Coordinate3 EdgeMidpoint, double FitRadius) : BrepSelectedRoundRefusal;

    /// <summary>Represents an open round whose cylinder contact cannot reach the original side edge.</summary>
    /// <param name="Edge">The selected guide in the input body.</param>
    /// <param name="EdgeMidpoint">The point at the midpoint of the selected guide's original interval.</param>
    /// <param name="FitRadius">The verified retry radius after the selected edge's fit margin, in model units.</param>
    public sealed record EndPastSideEdge(BrepEdgeId Edge, Coordinate3 EdgeMidpoint, double FitRadius) : BrepSelectedRoundRefusal;

    /// <summary>Represents a circular round whose contact rail extends past an attached block's side edge.</summary>
    /// <param name="Edge">The selected circular edge in the input record.</param>
    /// <param name="RadiusLimit">The geometric radius in model units at first contact with the side-edge endpoint.
    /// A clear round requires a smaller radius.</param>
    public sealed record ArcEndPastSideEdge(BrepEdgeId Edge, double RadiusLimit) : BrepSelectedRoundRefusal;

    /// <summary>Represents a round that reaches the footprint of a boss whose walls lean too far to continue onto the round.</summary>
    /// <param name="Edge">The selected edge in the input record.</param>
    /// <param name="Support">The input support face containing the footprint.</param>
    /// <param name="Wall">The attached wall whose normal exceeds the upright tolerance.</param>
    public sealed record WallsNotUpright(BrepEdgeId Edge, BrepFaceId Support, BrepFaceId Wall) : BrepSelectedRoundRefusal;

    /// <summary>A convex rim round leaves its supporting platform and enters the solid beyond a feature wall.</summary>
    /// <param name="Edge">The selected rim edge in the input record.</param>
    /// <param name="Support">The input platform that carries the round's circular rail.</param>
    /// <param name="Wall">The input feature wall bounding the material traversed by the rail.</param>
    public sealed record RoundIntoMaterial(BrepEdgeId Edge, BrepFaceId Support, BrepFaceId Wall) : BrepSelectedRoundRefusal;
}

/// <summary>Represents the proved causes of an unblendable selected round edge.</summary>
public enum BrepSelectedRoundUnblendableReason
{
    /// <summary>The two material sides continue tangentially through the edge.</summary>
    Smooth,
    /// <summary>The edge has a single face occurrence and bounds an open sheet.</summary>
    NotTwoFaces,
}
