// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Draft and DraftDefinition from solidcore/src/offset/draft.rs.

namespace TedToolkit.Geometry;

/// <summary>Defines the neutral plane, pull direction, and signed angle for drafting a face.</summary>
public sealed class SurfaceDraft
{
    /// <summary>Creates a draft and normalizes its plane normal and pull direction.</summary>
    /// <param name="neutralPlane">The plane defining the fixed hinge.</param>
    /// <param name="pullDirection">The direction in which the drafted face leans.</param>
    /// <param name="angleRadians">The finite signed angle between the drafted face and the pull.</param>
    /// <exception cref="ArgumentException">A direction is nonfinite or has length at most 1e-12, or the plane origin is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle is nonfinite.</exception>
    public SurfaceDraft(Plane3d neutralPlane, Vector3d pullDirection, double angleRadians)
        : this(new(neutralPlane.Origin, Normalize(neutralPlane.Normal, nameof(neutralPlane))),
            Normalize(pullDirection, nameof(pullDirection)), angleRadians, fromRecord: false) { }

    private SurfaceDraft(Plane3d neutralPlane, Vector3d pullDirection, double angleRadians, bool fromRecord)
    {
        if (!neutralPlane.Origin.IsFinite)
            throw new ArgumentException("The neutral origin must be finite.", nameof(neutralPlane));
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        if (fromRecord && (!IsUnit(neutralPlane.Normal) || !IsUnit(pullDirection)))
            throw new ArgumentException("A stored draft requires unit directions.");
        NeutralPlane = neutralPlane;
        PullDirection = pullDirection;
        AngleRadians = angleRadians;

        static bool IsUnit(Vector3d vector) => vector.IsFinite && Math.Abs(vector.Length - 1) <= 4e-15;
    }

    internal static SurfaceDraft FromStored(Plane3d neutralPlane, Vector3d pullDirection, double angleRadians) =>
        new(neutralPlane, pullDirection, angleRadians, fromRecord: true);

    private static Vector3d Normalize(Vector3d direction, string parameter) =>
        direction.TryGetLengthAndDirection(out var length, out var normalized) && length > 1e-12 ? normalized :
            throw new ArgumentException("A draft direction must be finite and longer than 1e-12.", parameter);

    /// <summary>Gets the neutral plane with a unit normal.</summary>
    public Plane3d NeutralPlane { get; }

    /// <summary>Gets the unit direction of the pull.</summary>
    public Vector3d PullDirection { get; }

    /// <summary>Gets the signed draft angle in radians.</summary>
    public double AngleRadians { get; }
}

/// <summary>Identifies the geometric reason a face surface could not be drafted.</summary>
public enum DraftSurfaceRefusal
{
    /// <summary>The operation succeeded.</summary>
    None,
    /// <summary>The original support is outside the planar and circular cone families.</summary>
    UnsupportedSupport,
    /// <summary>The plane is across the pull direction.</summary>
    PlaneAcrossPull,
    /// <summary>The pull lies in the neutral plane.</summary>
    PullInNeutralPlane,
    /// <summary>The intersection with the neutral plane has no well-conditioned hinge.</summary>
    PlaneParallelToNeutral,
    /// <summary>The draft angle exceeds the turn allowed by the hinge.</summary>
    AngleBeyondHinge,
    /// <summary>The hinge and pull give an undecidable lean direction.</summary>
    HingeAlongPull,
    /// <summary>The cone axis differs from the pull direction.</summary>
    AxisNotAlongPull,
    /// <summary>The cone axis lies in the neutral plane.</summary>
    AxisInNeutralPlane,
    /// <summary>The spline chart does not establish the orientation of the cone.</summary>
    SenseNotProved,
    /// <summary>The drafted wall closes within the face's span or its chart cannot be constructed.</summary>
    ConeCloses,
    /// <summary>The neutral plane reaches the source cone's apex or lies beyond it, leaving no hinge circle.</summary>
    NeutralPlanePastApex,
}

/// <summary>Retains a drafted analytic support, its spline chart, and the data that derives it.</summary>
public sealed partial class DraftedFaceSurface : ISurface3d
{
    internal DraftedFaceSurface(BSplineSurface form, ISurface3d support, BSplineSurface originalForm,
        ISurface3d originalSupport, bool outward, SurfaceDraft draft)
    {
        Form = form;
        Support = support;
        OriginalForm = originalForm;
        OriginalSupport = originalSupport;
        UsesOutwardNormal = outward;
        Draft = draft;
    }

    /// <summary>Gets the drafted spline in the original UV chart.</summary>
    public BSplineSurface Form { get; }

    /// <summary>Gets the plane, cylinder, or cone containing the drafted form.</summary>
    public ISurface3d Support { get; }

    /// <summary>Gets the spline chart before drafting.</summary>
    public BSplineSurface OriginalForm { get; }

    /// <summary>Gets the analytic support before drafting.</summary>
    public ISurface3d OriginalSupport { get; }

    /// <summary>Whether the natural surface normal agreed with the outward face use.</summary>
    public bool UsesOutwardNormal { get; }

    /// <summary>Gets the neutral plane, pull direction, and angle used to derive the surface.</summary>
    public SurfaceDraft Draft { get; }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => Form.Evaluate(u, v);

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        Form.EvaluateWithDerivatives(u, v);
}
