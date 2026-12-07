// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable geometry for perforation cut plans. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A flat region carried by a sheet panel.</summary>
/// <param name="Panel">The panel index.</param>
/// <param name="Region">The material region in the developed flat chart.</param>
public readonly record struct SheetPerforationMaterialRecord(int Panel, PlanarProfileRegionRecord Region);

/// <summary>A flat bend zone and its cut tabs.</summary>
/// <param name="Zone">The developed bend geometry.</param>
/// <param name="AngleRadians">The bend's spatial turn in radians.</param>
/// <param name="Tabs">The tab regions and the panels they ride with.</param>
public readonly record struct SheetPerforationBendZoneRecord(DevelopedSheetBendRecord Zone, double AngleRadians,
    ImmutableArray<SheetPerforationMaterialRecord> Tabs = default);

/// <summary>A perforation and its field's model cut policy.</summary>
/// <param name="Circle">The hole circle in flat coordinates.</param>
/// <param name="Field">The identifier of the owning perforation field.</param>
/// <param name="CutIntoSolid">Whether the field requests cut geometry.</param>
public readonly record struct SheetPerforationCutRequestRecord(SheetHoleRecord Circle, ulong Field, bool CutIntoSolid);

/// <summary>A portable pair of clockwise semicircles to cut through one panel.</summary>
/// <param name="Panel">The panel index.</param>
/// <param name="Outline">The planar cut outline.</param>
public readonly record struct SheetPerforationCutRecord(int Panel, PlanarProfileLoopRecord Outline);
