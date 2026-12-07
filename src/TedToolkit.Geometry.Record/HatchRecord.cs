// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/profile/line_family.rs and the historical hatch pattern records.

using System.Buffers;
using System.Collections.Immutable;
using System.Text;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable family of parallel hatch lines with signed spacing and an ordered dash cycle.</summary>
/// <param name="AngleRadians">The stroke direction from positive X, in radians.</param>
/// <param name="Origin">The origin of the family in pattern coordinates.</param>
/// <param name="TangentialStep">The change in tangential phase between successive lines.</param>
/// <param name="NormalStep">The signed spacing along the left normal.</param>
/// <param name="Dashes">Positive strokes, negative gaps, and zero-length dots.</param>
public sealed record HatchFamilyRecord(double AngleRadians, Coordinate2 Origin, double TangentialStep, double NormalStep,
    ImmutableArray<double> Dashes)
{
    /// <summary>Gets the ordered dash tokens. An empty array produces continuous strokes.</summary>
    public ImmutableArray<double> Dashes { get; init; } = Dashes.IsDefault ? [] : Dashes;

    /// <summary>Validates the stored frame, spacing, and dash cycle without normalizing them.</summary>
    /// <exception cref="ArgumentException">A value lies outside the supported domain or the dash cycle cannot advance.</exception>
    public void Validate()
    {
        if (!(Math.Abs(AngleRadians) <= 1e6 && Length(Origin.X) && Length(Origin.Y) &&
              Length(TangentialStep) && Length(NormalStep)) || NormalStep == 0 || !Dashes.IsDefault && Dashes.Length > 6)
            throw new ArgumentException("A stored hatch family requires a supported frame, spacing, and dash count.");
        if (Dashes.IsDefaultOrEmpty)
            return;
        var period = 0d;
        foreach (var dash in Dashes)
        {
            if (!Length(dash))
                throw new ArgumentException("A stored dash length exceeds the supported range.");
            period += Math.Abs(dash);
        }
        if (period == 0)
            throw new ArgumentException("A stored dash cycle requires positive total length.");
    }

    private static bool Length(double value) => Math.Abs(value) <= 1e5;
}

/// <summary>Stores a complete planar hatch mark.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(HatchMarkRecord.Line), "line")]
[JsonDerivedType(typeof(HatchMarkRecord.Dot), "dot")]
public abstract record HatchMarkRecord
{
    /// <summary>A positive-length stroke in the family direction.</summary>
    public sealed record Line(Coordinate2 Start, Coordinate2 End) : HatchMarkRecord;

    /// <summary>A point mark strictly inside the boundary.</summary>
    public sealed record Dot(Coordinate2 Position) : HatchMarkRecord;
}

/// <summary>A named hatch pattern in one shared coordinate system.</summary>
/// <param name="Name">The short ASCII pattern identifier.</param>
/// <param name="Description">The display description.</param>
/// <param name="Families">The line families in output order.</param>
public sealed record HatchPatternRecord(string Name, string Description, ImmutableArray<HatchFamilyRecord> Families)
{
    /// <summary>Gets continuous 45-degree lines with one unit of perpendicular spacing.</summary>
    public static HatchPatternRecord Lines45 { get; } = new("LINES_45", "Parallel lines at 45 degrees, 1 mm apart",
        [new(Math.PI / 4, default, 0, 1, [])]);

    /// <summary>Gets crossed 45- and 135-degree lines with one unit of perpendicular spacing.</summary>
    public static HatchPatternRecord CrossHatch { get; } = new("CROSS_HATCH", "Crossed lines at 45 and 135 degrees, 1 mm apart",
        [new(Math.PI / 4, default, 0, 1, []), new(3 * Math.PI / 4, default, 0, 1, [])]);

    /// <summary>Checks the stored metadata, family count, and numeric values.</summary>
    /// <exception cref="ArgumentException">The stored pattern exceeds a supported size or value limit.</exception>
    public void Validate()
    {
        if (Name is not { Length: >= 1 and <= 31 } || !char.IsAsciiLetterOrDigit(Name[0]))
            throw new ArgumentException("A hatch name needs an ASCII letter or digit followed by up to 30 characters.");
        foreach (var character in Name.AsSpan(1))
            if (!char.IsAsciiLetterOrDigit(character) && character is not ('_' or '-' or '$'))
                throw new ArgumentException("A hatch name contains an unsupported character.");
        if (Description is null || Description.Length > 160)
            throw new ArgumentException("A hatch description needs at most 80 Unicode scalar values.");
        var remaining = Description.AsSpan();
        var size = 0;
        while (!remaining.IsEmpty)
        {
            if (Rune.DecodeFromUtf16(remaining, out var rune, out var chars) != OperationStatus.Done ||
                Rune.IsControl(rune) || ++size > 80)
                throw new ArgumentException("A hatch description needs at most 80 Unicode scalar values without controls.");
            remaining = remaining[chars..];
        }
        if (Families.IsDefaultOrEmpty || Families.Length > 64)
            throw new ArgumentException("A stored hatch pattern needs between one and 64 families.");
        foreach (var family in Families)
        {
            if (family is null)
                throw new ArgumentException("Every stored hatch family must have a definition.");
            family.Validate();
        }
    }
}

/// <summary>A portable planar region for hatch expansion.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(PolygonHatchRegionRecord), "polygon")]
[JsonDerivedType(typeof(CircularHatchRegionRecord), "circle")]
public abstract record HatchRegionRecord;

/// <summary>A portable polygon and its optional disjoint holes.</summary>
/// <param name="Outer">Cyclic outer vertices with implicit closure.</param>
/// <param name="Holes">Cyclic hole vertices with implicit closure.</param>
public sealed record PolygonHatchRegionRecord(ImmutableArray<Coordinate2> Outer,
    ImmutableArray<ImmutableArray<Coordinate2>> Holes) : HatchRegionRecord
{
    /// <summary>Gets the hole loops.</summary>
    public ImmutableArray<ImmutableArray<Coordinate2>> Holes { get; init; } = Holes.IsDefault ? [] : Holes;
}

/// <summary>A portable disk or concentric annulus.</summary>
/// <param name="Center">The shared center.</param>
/// <param name="Radius">The outer radius.</param>
/// <param name="InnerRadius">The radius of the optional hole.</param>
public sealed record CircularHatchRegionRecord(Coordinate2 Center, double Radius, double? InnerRadius = null) : HatchRegionRecord;
