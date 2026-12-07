// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Joint::Edge in solidcore-ops/src/bead.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>Represents one selected edge and its ordered planar weld leg sizes.</summary>
/// <param name="BodyIndex">The zero-based index of the source body in the batch.</param>
/// <param name="EdgeIndex">The zero-based index of the joint edge in that body.</param>
/// <param name="FirstLeg">The positive distance from the root to the toe on the first support.</param>
/// <param name="SecondLeg">The positive distance from the root to the toe on the second support.</param>
/// <param name="FirstSupport">The face index for the first leg. Omit both support indices to use radial order.</param>
/// <param name="SecondSupport">The face index for the second leg when the first support is supplied.</param>
public readonly record struct WeldBeadJointRecord(int BodyIndex, int EdgeIndex, double FirstLeg, double SecondLeg,
    int? FirstSupport = null, int? SecondSupport = null);
