// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/cell_grid.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable cell outline shape.</summary>
public enum CellGridShapeRecord
{
    /// <summary>A regular hexagon.</summary>
    Hexagon,
    /// <summary>A square.</summary>
    Square,
    /// <summary>An equilateral triangle.</summary>
    Triangle,
    /// <summary>A circle.</summary>
    Circle,
    /// <summary>A regular polygon with a stored number of sides.</summary>
    RegularPolygon,
    /// <summary>A convex cell of seeded sites on a hexagonal lattice.</summary>
    Voronoi,
}

/// <summary>The portable lattice arrangement for circles and regular polygons.</summary>
public enum CellCenterGridRecord
{
    /// <summary>Staggered columns.</summary>
    Hexagonal,
    /// <summary>Aligned rows and columns.</summary>
    Square,
}

/// <summary>The portable treatment of cells at a clipping boundary.</summary>
public enum CellGridClippingRecord
{
    /// <summary>Keeps complete cells inside the field.</summary>
    Whole,
    /// <summary>Snaps eligible boundaries to lattice lines.</summary>
    Snap,
    /// <summary>Trims cells to the drawn boundary.</summary>
    Free,
}

/// <summary>Stores the parameters of a planar cell grid.</summary>
public sealed record CellGridSpecificationRecord(CellGridShapeRecord Shape = CellGridShapeRecord.Hexagon, int Sides = 8,
    CellCenterGridRecord CenterGrid = CellCenterGridRecord.Hexagonal, double Size = 5, double Web = 1.2,
    double AngleRadians = 0, Coordinate2 Anchor = default, CellGridClippingRecord Clipping = CellGridClippingRecord.Snap,
    CellGridClippingRecord? KeepoutClipping = null, int SnapInset = 0, double Margin = 0)
{
    /// <summary>Gets the seed that selects the site offsets of the Voronoi grid.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public uint Seed { get; init; }

    /// <summary>Gets the optional Voronoi irregularity from zero through one. An absent value uses 0.7.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public double? Irregularity { get; init; }

    /// <summary>Gets the requested corner radius of a complete indexed Voronoi opening, in model units.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public double CornerRadius { get; init; }
}

/// <summary>Stores a sketched cell and its repeating lattice.</summary>
/// <param name="Profile">One closed profile of lines and circular arcs in cell coordinates.</param>
/// <param name="PitchX">The distance between cell origins along one row.</param>
/// <param name="PitchY">The distance between rows.</param>
/// <param name="Origin">The point to place at each lattice station. An absent value uses the region centroid.</param>
/// <param name="Stagger">The row shift as a fraction of <paramref name="PitchX"/>.</param>
/// <param name="CellAngleRadians">The turn of the profile about its own origin before the grid rotation.</param>
/// <param name="Flip">Whether to reflect cells in the vertical axis when the sum of their indices is odd.</param>
public sealed record SketchCellRecord(PlanarProfileLoopRecord Profile, double PitchX, double PitchY,
    Coordinate2? Origin = null, double Stagger = 0, double CellAngleRadians = 0, bool Flip = false);

/// <summary>Stores a complete cell in sketch-plane coordinates.</summary>
public sealed record WholeGridCellRecord(long I, long J, Coordinate2 Center, PlanarProfileLoopRecord Outline, double Area);

/// <summary>Records which treatment was used for an opening.</summary>
public enum CellOpeningKindRecord
{
    /// <summary>The complete opening is in the field.</summary>
    Whole,
    /// <summary>The opening was trimmed directly to the drawn field.</summary>
    Free,
    /// <summary>The opening follows snapped lattice edges.</summary>
    Snapped,
    /// <summary>The opening uses the largest accepted single-chord piece.</summary>
    Fallback,
}

/// <summary>Stores the center, treatment, boundaries, and area of an opening.</summary>
public sealed record CellGridOpeningRecord(long I, long J, CellOpeningKindRecord Kind, Coordinate2 Center,
    ImmutableArray<PlanarProfileLoopRecord> Loops, double Area);

/// <summary>Stores the planned cells, counts, area, and any geometry diagnostics.</summary>
public sealed record CellGridPlanRecord(ImmutableArray<CellGridOpeningRecord> Cells, int WholeCount, int PartialCount,
    double OpenArea, ImmutableArray<string> Warnings)
{
    /// <summary>The number of partial openings selected by the single-chord rule.</summary>
    public int FallbackCount { get; init; }
}
