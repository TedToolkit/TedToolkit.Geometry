// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric fields of SolidCore's portable BeadOutline. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Stores a bead's geometry in the developed sheet.</summary>
/// <param name="Footprint">The four counterclockwise corners.</param>
/// <param name="Centerline">The developed line between the ramp ends.</param>
/// <param name="CrownWidth">The width of the crown between its adjoining bends.</param>
/// <param name="CrownLength">The length of the crown between its end ramps.</param>
public sealed record DevelopedSheetBeadRecord(ImmutableArray<Coordinate2> Footprint, ProfileLineRecord Centerline,
    double CrownWidth, double CrownLength);
