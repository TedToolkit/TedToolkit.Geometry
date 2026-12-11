// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_executive/session/planar_bands.rs::{band,inward} and error/blend/band.rs.

namespace TedToolkit.Geometry;

/// <summary>An unavailable input while evaluating the inward direction of a planar chamfer band.</summary>
public enum BrepChamferBandInput
{
    /// <summary>The selected edge has no face use.</summary>
    EdgeUse,
    /// <summary>The selected edge has no support across its planar face.</summary>
    OtherSupport,
    /// <summary>No nearest point was found on the other support.</summary>
    FootOnOtherSupport,
}

public sealed partial class Brep
{
    /// <summary>Drops a band station onto its opposite support and projects the signed natural normal into the shared plane.</summary>
    /// <remarks>The other support can be an affine plane or an unlabelled linear extrusion with uniform positive
    /// weights whose translation is parallel to the shared plane normal. The sign is the other rail's solver offset.</remarks>
    public bool TryGetPlanarChamferBandInward(BrepEdgeId blendedEdge, BrepFaceId sharedFace, Point3d station,
        double otherOffset, out Vector3d inward, out BrepChamferBandInput? missing)
    {
        _ = RequireEdgeForQuery(blendedEdge);
        var shared = RequireFaceForQuery(sharedFace);
        if (!station.IsFinite)
            throw new ArgumentException("The band station must be finite.", nameof(station));
        if (!double.IsFinite(otherOffset) || otherOffset == 0)
            throw new ArgumentOutOfRangeException(nameof(otherOffset));
        inward = default;
        missing = null;
        var uses = GetRadialEdgeUses(blendedEdge);
        if (uses.IsEmpty)
        {
            missing = BrepChamferBandInput.EdgeUse;
            return false;
        }
        if (!uses.ToArray().Any(use => use.Face == sharedFace))
            throw new ArgumentException("The guide has no edge occurrence on the shared face.", nameof(sharedFace));
        if (ReadJoinPlane(shared) is not { } plane)
            return false;
        if (uses.Length == 1)
        {
            missing = BrepChamferBandInput.OtherSupport;
            return false;
        }
        if (uses.Length != 2 || uses[0].Face == uses[1].Face)
            return false;
        var other = GetFace(uses[0].Face == sharedFace ? uses[1].Face : uses[0].Face);
        var support = other.Surface;
        if (ReadJoinPlane(other) is { } otherPlane)
        {
            // A plane's natural normal is constant over its entire domain (the upstream straight-band shortcut).
            return TryProjectChamferBandNormal(otherPlane.Normal, plane.Normal, otherOffset, out inward);
        }
        if (other.SurfaceLabel is not null || other.ProceduralBlend is not null || other.ProceduralSweep is not null ||
            !IsNormalBandExtrusion(support, plane.Normal))
            return false;
        if (!support.TryDropPoint(station, out var drop))
        {
            missing = BrepChamferBandInput.FootOnOtherSupport;
            return false;
        }
        var jet = support.EvaluateJet(drop.Parameters.X, drop.Parameters.Y, SplineKnotSide.Left, SplineKnotSide.Left);
        return jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var natural) &&
            TryProjectChamferBandNormal(natural, plane.Normal, otherOffset, out inward);
    }

    private static bool TryProjectChamferBandNormal(Vector3d normal, Vector3d planeNormal, double otherOffset, out Vector3d inward)
    {
        var signed = normal.Scale(Math.Sign(otherOffset));
        var projected = signed.Subtract(planeNormal.Scale(signed.Dot(planeNormal)));
        inward = default;
        return projected.LengthSquared >= 1e-24 && projected.TryNormalizeDirection(out inward);
    }

    private static bool IsNormalBandExtrusion(BSplineSurface surface, Vector3d normal)
    {
        var alongU = surface.DegreeU == 1 && surface.ControlPointCountU == 2;
        if (!alongU && !(surface.DegreeV == 1 && surface.ControlPointCountV == 2))
            return false;
        var weights = surface.Weights;
        foreach (var w in weights)
            if (!(w > 0 && w == weights[0]))
                return false;
        var n = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var points = surface.ControlPoints;
        var a = points[0];
        var b = points[alongU ? n : 1];
        if (!b.OffsetFrom(a).TryNormalizeDirection(out var axis) || axis.Cross(normal).Length > 1e-12)
            return false;
        for (var i = 1; i < n; i++)
        {
            var p = points[alongU ? i : 2*i];
            var q = points[alongU ? i+n : 2*i+1];
            if (!SameDelta(p.X, q.X, a.X, b.X) || !SameDelta(p.Y, q.Y, a.Y, b.Y) || !SameDelta(p.Z, q.Z, a.Z, b.Z))
                return false;
        }
        return true;

        static bool SameDelta(double p, double q, double a, double b) =>
            FloatingPointExpansion.AddWithResidual(q, -p) == FloatingPointExpansion.AddWithResidual(b, -a);
    }
}
