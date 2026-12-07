// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's mesh reconstruction result and representation kind. See NOTICE.

namespace TedToolkit.Geometry.Record;

/// <summary>Identifies the representation certified by source mesh reconstruction.</summary>
public enum FacetMeshReconstructionKind
{
    /// <summary>The reconstructed boundary is described by certified planes and cylinders.</summary>
    Analytic,
    /// <summary>The boundary retains the source facets, merging adjacent coplanar triangles into face loops.</summary>
    Faceted,
}

/// <summary>Contains a portable reconstructed solid and the representation selected for it.</summary>
/// <param name="Body">The manifold, material-oriented B-rep in source model units.</param>
/// <param name="Kind">The representation certified for this boundary.</param>
public sealed record FacetMeshReconstructionRecord(BrepRecord Body, FacetMeshReconstructionKind Kind);
