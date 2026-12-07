// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's persistent reduced mesh result. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Describes input or numeric failures in a persistent mesh reduction.</summary>
public enum FacetMeshReductionRefusalRecord
{
    /// <summary>The mesh was admitted.</summary>
    None,
    /// <summary>A source point is nonfinite.</summary>
    NonfinitePosition,
    /// <summary>Corner attributes have the wrong count or contain a nonfinite vector.</summary>
    InvalidCornerNormals,
    /// <summary>A triangle repeats a corner or refers to a missing vertex.</summary>
    InvalidTriangle,
    /// <summary>Two faces use the same indices with opposite winding.</summary>
    OppositeDuplicate,
    /// <summary>Repeated faces disagree on their corner attributes.</summary>
    DuplicateCornerNormals,
    /// <summary>An edge has too many distinct incident faces or two uses with the same direction.</summary>
    NonManifold,
    /// <summary>The target triangle count is negative.</summary>
    NegativeTarget,
    /// <summary>A face has zero area or its orientation cannot be certified.</summary>
    UncertainTriangle,
    /// <summary>A face or vertex quadric is outside the finite numeric range.</summary>
    QuadricOverflow,
    /// <summary>The volume sign of a closed mesh repaired by duplicate removal cannot be certified.</summary>
    UncertainVolume,
}

/// <summary>Stores a reduced indexed mesh and the counts of its retained and original facets.</summary>
/// <param name="Mesh">The compact mesh with unchanged positions for retained vertices.</param>
/// <param name="CornerNormals">The original or retained-endpoint vector for each output triangle corner, when supplied.</param>
/// <param name="OriginalTriangleCount">The input triangle count before duplicate removal and edge collapse.</param>
/// <param name="RemovedDuplicateTriangleCount">The count of identical facet uses removed before considering collapses.</param>
/// <param name="IsClosed">Whether the retained triangles form closed consistently oriented components.</param>
public sealed record FacetMeshReductionRecord(FacetMeshRecord Mesh, ImmutableArray<Coordinate3>? CornerNormals,
    int OriginalTriangleCount, int RemovedDuplicateTriangleCount, bool IsClosed);
