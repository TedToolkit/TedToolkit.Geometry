// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's record/brep/sweep.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>An affine map from one face parameter to one screw wall parameter, in endpoint form.</summary>
/// <param name="From">The first parameter of the map's input chart.</param>
/// <param name="To">The last parameter of the input chart.</param>
/// <param name="SourceFrom">The value of the screw wall parameter at <paramref name="From"/>.</param>
/// <param name="SourceTo">The value of the screw wall parameter at <paramref name="To"/>.</param>
public readonly record struct ScrewSweepChartAxisRecord(double From, double To, double SourceFrom, double SourceTo)
{
    internal bool IsValid => double.IsFinite(From) && double.IsFinite(To) && double.IsFinite(SourceFrom) &&
        double.IsFinite(SourceTo) && To > From && SourceFrom != SourceTo;
}

/// <summary>A radial offset station for a screw wall.</summary>
/// <param name="Angle">The physical rotation in radians.</param>
/// <param name="Offset">The model-space displacement before rotation.</param>
public readonly record struct ScrewSweepOffsetRecord(double Angle, double Offset);

/// <summary>The screw motion and parameter map retained alongside a face's existing spline.</summary>
/// <param name="Profile">The polynomial or positive-weight rational forming curve.</param>
/// <param name="Origin">A point on the axis of the screw motion.</param>
/// <param name="Axis">The unit direction of the axis.</param>
/// <param name="Pitch">The signed advance per turn in model units.</param>
/// <param name="Stations">The ascending stations, in radians, that also set the angle span knots.</param>
/// <param name="U">The map from the face's U to its corresponding screw coordinate.</param>
/// <param name="V">The map from the face's V to its corresponding screw coordinate.</param>
/// <param name="Swapped">Whether the sweep angle follows V. Otherwise it follows U.</param>
/// <param name="FormDeviationBound">The writer's deviation bound from zero through 1000 model units. Readers verify the net independently.</param>
public sealed record ScrewSweepFaceDefinitionRecord(SplineCurveRecord Profile, Coordinate3 Origin, Coordinate3 Axis,
    double Pitch, ImmutableArray<double> Stations, ScrewSweepChartAxisRecord U, ScrewSweepChartAxisRecord V,
    bool Swapped, double FormDeviationBound)
{
    /// <summary>Gets the explicit half angles in radians, one per span. The default derives them from the stations.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public ImmutableArray<double> HalfAngles { get; init; }

    /// <summary>Gets the radial motion direction when the wall has a radial law.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public Coordinate3? RadialDirection { get; init; }

    /// <summary>Gets the sorted radial offset stations, or the default array for a plain screw.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public ImmutableArray<ScrewSweepOffsetRecord> RadialOffsets { get; init; }

    /// <summary>Gets the optional row-vector matrix for a placement after screw evaluation.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public ImmutableArray<double> Placement { get; init; }

    /// <summary>Gets whether readers may use <see cref="FormDeviationBound"/> to certify a differing authored spline.</summary>
    /// <remarks>The default requires the spline rebuilt from the screw definition, up to rounding.
    /// When enabled, a reader may certify a different spline with the same chart, degrees, knots and weights.
    /// The bound is checked independently on import.</remarks>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public bool CertifyAuthoredFormWithinBound { get; init; }

    internal void ValidateStructure()
    {
        BrepRecord.Require(Profile is not null && Origin.IsFinite && IsUnit(Axis) && double.IsFinite(Pitch) && Pitch != 0,
            "A screw wall requires a spline profile, a finite unit axis and a nonzero pitch.");
        BrepRecord.ValidateCurve(Profile);
        BrepRecord.Require(!Stations.IsDefault && Stations.Length is >= 2 and <= 12_001 && U.IsValid && V.IsValid &&
            FormDeviationBound is >= 0 and <= 1_000, "Invalid screw wall station chart or form bound.");
        var previous = double.NegativeInfinity;
        foreach (var station in Stations)
        {
            BrepRecord.Require(double.IsFinite(station) && station > previous, "Screw wall stations must be finite and increasing.");
            previous = station;
        }
        if (!HalfAngles.IsDefault)
        {
            BrepRecord.Require(HalfAngles.Length == Stations.Length - 1,
                "A screw wall requires one half angle per span.");
            foreach (var half in HalfAngles)
                BrepRecord.Require(half > 0 && half <= Math.Tau / 16,
                    "A screw half angle must be positive and at most one sixteenth of a turn.");
        }
        if (RadialDirection is { } direction)
        {
            BrepRecord.Require(IsUnit(direction) && Math.Abs(Dot(direction, Axis)) <= 1e-9 &&
                !RadialOffsets.IsDefault && RadialOffsets.Length is >= 1 and <= 1024,
                "A radial law requires an orthogonal unit direction and at least one offset.");
            previous = double.NegativeInfinity;
            foreach (var offset in RadialOffsets)
            {
                BrepRecord.Require(double.IsFinite(offset.Angle) && offset.Angle > previous && double.IsFinite(offset.Offset),
                    "Radial offsets need finite values and strictly increasing angles.");
                previous = offset.Angle;
            }
        }
        else
            BrepRecord.Require(RadialOffsets.IsDefaultOrEmpty, "Radial offsets require a direction.");

        BrepRecord.Require(Placement.IsDefaultOrEmpty || Placement.Length == 16 && Placement.All(double.IsFinite),
            "A placed screw wall requires sixteen finite matrix coefficients.");

        static bool IsUnit(Coordinate3 v) => v.IsFinite && Math.Abs(Dot(v, v) - 1) <= 2e-9;
        static double Dot(Coordinate3 first, Coordinate3 second) => first.X * second.X + first.Y * second.Y + first.Z * second.Z;
    }
}
