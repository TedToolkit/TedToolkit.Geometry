// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts WeldGap and the WeldNotBuilt diagnostics in solidcore/src/error/blend{,/weld}.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies an unsupported construction in the weld bead algorithms.</summary>
public enum WeldBeadGap
{
    /// <summary>The corner of beads sharing a vertex cannot be constructed.</summary>
    BeadsMeetAtVertex,
    /// <summary>The concave arc has no certified sagitta bound against its support.</summary>
    ConcaveNotProved,
    /// <summary>The convex arc has no certified overhang bound against its support.</summary>
    ConvexNotProved,
    /// <summary>The planar construction requires a straight joint between two planes.</summary>
    CurvedJoint,
    /// <summary>Another face stands beyond the toe within reach of the bead.</summary>
    FaceBeyondToe,
    /// <summary>The setbacks form an obtuse toe at the material wedge.</summary>
    ObtuseToe,
    /// <summary>Containment of the strip between the toe and the root was inconclusive.</summary>
    StripNotProved,
}

/// <summary>Exposes the unsupported construction identified by a weld operation.</summary>
public static class WeldBeadDiagnostics
{
    /// <summary>Gets the specific unsupported construction proved by the straight sweep.</summary>
    public static WeldBeadGap? GetUnsupportedGap(this StraightWeldBeadFailure failure) =>
        failure.Reason == StraightWeldBeadRefusal.ObtuseToe ? WeldBeadGap.ObtuseToe : null;

    /// <summary>Returns the SolidCore diagnostic text for an unsupported weld construction.</summary>
    public static string GetMessage(this WeldBeadGap gap) => gap switch
    {
        WeldBeadGap.BeadsMeetAtVertex => "unsupported: this corner of weld beads meeting at a vertex is not built yet (#17916)",
        WeldBeadGap.ConcaveNotProved => "unsupported: a concave weld bead is built only on planes and on the outside of cylinders, cones and spheres so far; on this face its arc is not proved to stay off the face",
        WeldBeadGap.ConvexNotProved => "unsupported: a convex weld bead on a joint that is not a straight edge between two planes is built only on planes and on the outside of cylinders, cones and spheres so far; on this face its arc is not proved to stay off the face",
        WeldBeadGap.CurvedJoint => "unsupported: the exact weld bead is built only along a straight edge between two planes; the bead body builds on any joint",
        WeldBeadGap.FaceBeyondToe => "unsupported: a convex weld bead is not built where another face of the part stands over it beyond a toe (an undercut lip, a dovetail, a hem); this face crosses the toe's normal within the bead's reach",
        WeldBeadGap.ObtuseToe => "unsupported: a weld bead with an obtuse toe (one leg at most the other's cosine of the angle between the faces) is not built yet",
        WeldBeadGap.StripNotProved => "unsupported: a weld bead between two bodies is built only where its strip from the root to the toe is proved on the face; here the proof did not finish",
        _ => throw new ArgumentOutOfRangeException(nameof(gap)),
    };
}
