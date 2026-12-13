// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SpaceMap, Box3, Jacobian3 and JetEnclosure from solidcore/src/deform.rs.

namespace TedToolkit.Geometry;

/// <summary>A centred enclosure of a spatial map over a supplied box.</summary>
/// <param name="Jacobian">Three interval columns multiplying displacement from the box midpoint.</param>
/// <param name="Slack">An additive enclosure of the remaining displacement in model coordinates.</param>
public readonly record struct SpaceMapJet3d(SurfaceMorphJacobianBounds Jacobian, Bounds3d Slack);

/// <summary>A deterministic spatial deformation with optional certificates over finite boxes.</summary>
public interface ISpaceMap3d
{
    /// <summary>Maps a finite point to its deformed location.</summary>
    bool TryMapPoint(Point3d point, out Point3d mapped);

    /// <summary>Encloses the image of every point in the source box when the map can certify it.</summary>
    bool TryEncloseMappedBounds(Bounds3d source, out Bounds3d mapped)
    {
        mapped = default;
        return false;
    }

    /// <summary>Bounds the displacement from the mapped midpoint by Jacobian times source displacement plus slack.</summary>
    bool TryEncloseCenteredJet(Bounds3d source, out SpaceMapJet3d jet)
    {
        jet = default;
        return false;
    }
}

public sealed partial class SurfaceMorphMap : ISpaceMap3d
{
    /// <summary>Encloses the first-order displacement over the supported continuously differentiable region.</summary>
    public bool TryEncloseCenteredJet(Bounds3d source, out SpaceMapJet3d jet)
    {
        jet = default;
        if (!source.IsValid || !source.IsBounded || !TryEncloseJacobian(source, out var jacobian))
            return false;
        // In this region the projection does not cross a clamp. Integrating its enclosed
        // derivative along the segment from the midpoint needs no additional displacement.
        jet = new(jacobian, new Bounds3d(new Point3d(0, 0, 0)));
        return true;
    }
}
