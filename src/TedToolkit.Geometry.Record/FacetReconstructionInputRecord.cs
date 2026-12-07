// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Represents the normalized input and candidate directions in SolidCore's mesh reconstruction. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A candidate extrusion direction and twice the source triangle area supporting it.</summary>
public readonly record struct FacetReconstructionAxisRecord(Coordinate3 Direction, double DoubledArea);

/// <summary>A compact, consistently wound source mesh and its candidate extrusion directions.</summary>
public sealed record FacetReconstructionInputRecord(FacetMeshRecord Mesh, ImmutableArray<FacetReconstructionAxisRecord> Axes);

/// <summary>A refusal encountered while preparing a source mesh for reconstruction.</summary>
public enum FacetReconstructionRefusalRecord
{
    /// <summary>Input preparation succeeded.</summary>
    None,
    /// <summary>The reconstruction tolerance is outside the range 1e-6 through 1.</summary>
    Tolerance,
    /// <summary>The source has more than 50,000 triangles.</summary>
    TriangleLimit,
    /// <summary>The source has more than 150,000 positions.</summary>
    PositionLimit,
    /// <summary>A position is nonfinite or cannot be represented safely in the welding grid.</summary>
    CoordinateRange,
    /// <summary>Welding exceeded the source vertex comparison budget.</summary>
    WeldWorkLimit,
    /// <summary>A triangle refers to a missing source point.</summary>
    MissingVertex,
    /// <summary>No nondegenerate triangles remain after welding.</summary>
    EmptySurface,
    /// <summary>A retained triangle has no usable normal.</summary>
    DegenerateTriangle,
    /// <summary>A mesh edge lacks two oppositely directed uses after winding repair.</summary>
    NonManifold,
    /// <summary>The prepared triangles could not be assembled into a valid faceted solid.</summary>
    FacetedTopology,
    /// <summary>The reconstructed boundary does not enclose the source mesh volume within the acceptance limit.</summary>
    VolumeMismatch,
}
