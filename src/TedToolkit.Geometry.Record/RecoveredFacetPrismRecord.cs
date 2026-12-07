// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Represents SolidCore's recovered prism in faceted_exchange/decode_geometry.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A straight prism recovered from source corners or a faceted boundary.</summary>
/// <param name="Section">The outline in the base placement's local XY coordinates.</param>
/// <param name="Depth">The positive distance from the base to the opposite end along the local Z direction.</param>
/// <param name="Placement">The recovered base origin and axes.</param>
public sealed record RecoveredFacetPrismRecord(ImmutableArray<Coordinate2> Section, double Depth, FacetPlacementRecord Placement);
