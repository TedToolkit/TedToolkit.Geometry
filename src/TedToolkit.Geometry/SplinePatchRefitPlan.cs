// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rectangular patch requests and shared rows in surface_cvs/edit.rs.

namespace TedToolkit.Geometry;

/// <summary>Specifies the desired spline space and fixed sides of one rectangular chart.</summary>
/// <param name="Source">The original clamped polynomial surface.</param>
/// <param name="DegreeU">The U degree in the new space, from one through 17.</param>
/// <param name="DegreeV">The V degree in the new space, from one through 17.</param>
/// <param name="SpansU">The positive number of U spans. Degree plus span count cannot exceed 4096.</param>
/// <param name="SpansV">The positive number of V spans. Degree plus span count cannot exceed 4096.</param>
/// <param name="Held">Sides to hold exactly against unedited neighbors. Other unpaired sides are free.</param>
public readonly record struct SplinePatchRefitPlan(BSplineSurface Source, int DegreeU, int DegreeV, int SpansU, int SpansV,
    SurfaceBoundarySides Held = SurfaceBoundarySides.None);

/// <summary>Identifies two whole sides that must share one control row after fitting.</summary>
/// <param name="First">Zero-based index of the first patch in the refit request.</param>
/// <param name="FirstSide">One side of the first chart.</param>
/// <param name="Second">Zero-based index of the second patch, or the first index for a seam.</param>
/// <param name="SecondSide">One side of the second chart.</param>
/// <param name="Reversed">Whether the two rows run in opposite directions as their varying parameters increase.</param>
/// <remarks>A seam connects opposite sides of one patch in matching parameter order. On a shared edge
/// between patches, the lower index supplies the row. Supply the joins in ascending topology edge order
/// to reproduce the same traversal when multiple held members can lead a group.</remarks>
public readonly record struct SplinePatchRefitJoin(int First, SurfaceBoundarySides FirstSide, int Second,
    SurfaceBoundarySides SecondSide, bool Reversed = false);
