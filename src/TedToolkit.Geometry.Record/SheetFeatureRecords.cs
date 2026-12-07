// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable sheet perforation and bead values in SolidCore. See NOTICE.

namespace TedToolkit.Geometry.Record;

/// <summary>A circular perforation in the coordinates of a flat sheet.</summary>
/// <param name="Center">The circle center in the flat chart.</param>
/// <param name="Radius">The circle radius in model units.</param>
public readonly record struct SheetHoleRecord(Coordinate2 Center, double Radius);

/// <summary>Stores the material removed by a perforation at unit density.</summary>
/// <param name="RemovedVolume">The removed volume in cubic model units.</param>
/// <param name="SurfaceAreaChange">The hole wall area minus the openings in the sheet faces.</param>
/// <param name="Centroid">The world-space centroid of the removed material.</param>
/// <param name="InertiaDiagonal">The XX, YY and ZZ entries of the inertia tensor about the centroid.</param>
/// <param name="InertiaOffDiagonal">The YZ, ZX and XY entries of the inertia tensor about the centroid.</param>
public readonly record struct SheetHoleMassRecord(double RemovedVolume, double SurfaceAreaChange, Coordinate3 Centroid,
    Coordinate3 InertiaDiagonal, Coordinate3 InertiaOffDiagonal);

/// <summary>Stores the section of a bead and its two end ramps.</summary>
/// <param name="Depth">The height of the crown above its base face.</param>
/// <param name="Width">The width between the virtual sharp edges on the base face.</param>
/// <param name="FlankAngleRadians">The angle between a flank and the base face.</param>
/// <param name="BaseRadius">The inner radius of the bends at the base.</param>
/// <param name="CrownRadius">The inner radius of the bends at the crown.</param>
/// <param name="EndLength">The distance along a ramp between its virtual sharp edges.</param>
public readonly record struct SheetBeadSectionRecord(double Depth, double Width, double FlankAngleRadians,
    double BaseRadius, double CrownRadius, double EndLength);

/// <summary>Stores a bead in the chart of a planar panel.</summary>
/// <param name="Panel">The index of the panel into which the bead is pressed.</param>
/// <param name="Start">The first end ramp's virtual sharp on the base face.</param>
/// <param name="End">The other end ramp's virtual sharp on the base face.</param>
/// <param name="FarSide">True when the bead stands out from the face a thickness into the sheet.</param>
/// <param name="Section">The shape of the sides and ramps.</param>
public readonly record struct SheetBeadRecord(int Panel, Coordinate2 Start, Coordinate2 End, bool FarSide, SheetBeadSectionRecord Section);
