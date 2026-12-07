// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable groove contracts in solidcore-record/src/threads.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The side of the thread pair.</summary>
public enum ThreadSideRecord
{
    /// <summary>A thread on a shaft or a screw.</summary>
    External,
    /// <summary>A thread in a hole or a nut.</summary>
    Internal,
}

/// <summary>The metric profile of a groove request.</summary>
public enum MetricThreadFormRecord
{
    /// <summary>The general-purpose ISO M profile.</summary>
    M,
    /// <summary>The MJ profile with a controlled external root.</summary>
    Mj,
}

/// <summary>A request for a metric cutting groove using nominal dimensions and an optional standard tolerance class.</summary>
/// <param name="Form">The M or MJ profile.</param>
/// <param name="MajorDiameter">The nominal major diameter in millimetres.</param>
/// <param name="Pitch">The pitch in millimetres.</param>
/// <param name="Side">The side to be cut.</param>
/// <param name="ToleranceClass">The canonical class name, or null to cut the basic groove.</param>
public readonly record struct MetricThreadGrooveRequestRecord(MetricThreadFormRecord Form, double MajorDiameter, double Pitch,
    ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for a Unified cutting groove using inch dimensions and an optional standard tolerance class.</summary>
/// <param name="Series">The series name, such as <c>UNC</c>, <c>12UN</c>, or <c>UNS</c>.</param>
/// <param name="MajorDiameterInches">The nominal major diameter in inches.</param>
/// <param name="ThreadsPerInch">The thread count per inch.</param>
/// <param name="Side">The side to be cut.</param>
/// <param name="ToleranceClass">The canonical class name, or null to cut the basic groove.</param>
public readonly record struct UnifiedThreadGrooveRequestRecord(string Series, double MajorDiameterInches, double ThreadsPerInch,
    ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for a listed UNJ cutting groove and an optional MIL-S-8879C class.</summary>
/// <param name="Series">The published series name, such as <c>UNJC</c> or <c>8UNJ</c>.</param>
/// <param name="MajorDiameterInches">The nominal major diameter in inches.</param>
/// <param name="ThreadsPerInch">The thread count per inch.</param>
/// <param name="Side">The side to be cut.</param>
/// <param name="ToleranceClass">The canonical class name, or null to cut the basic groove.</param>
public readonly record struct UnjThreadGrooveRequestRecord(string Series, double MajorDiameterInches, double ThreadsPerInch,
    ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for a screw-thread insert groove identified by its inch or metric STI designation.</summary>
/// <param name="Designation">A listed designation ending in <c>STI</c>, such as <c>1/4-20 STI</c> or <c>M8x1.25 STI</c>.</param>
/// <param name="Side">The side to be cut.</param>
/// <param name="ToleranceClass">The canonical inch class name, or null to cut the basic groove.</param>
public readonly record struct StiThreadGrooveRequestRecord(string Designation, ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for an Acme-family cutting groove.</summary>
/// <param name="Series">The published series name, such as <c>Acme</c>, <c>Stub Acme</c>, or <c>sanitary fitting</c>.</param>
/// <param name="MajorDiameterInches">The nominal major diameter in inches.</param>
/// <param name="ThreadsPerInch">The thread count per inch.</param>
/// <param name="Side">The side to be cut.</param>
/// <param name="ToleranceClass">The canonical class name, or null to cut the basic groove.</param>
public readonly record struct AcmeThreadGrooveRequestRecord(string Series, double MajorDiameterInches, double ThreadsPerInch,
    ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for a metric trapezoidal cutting groove.</summary>
/// <param name="MajorDiameterMillimetres">The nominal major diameter in millimetres.</param>
/// <param name="PitchMillimetres">The ISO 2902 pitch in millimetres.</param>
/// <param name="Side">The side to be cut.</param>
/// <param name="ToleranceClass">The canonical ISO 2903 class, or null to cut the basic groove.</param>
public readonly record struct TrapezoidalThreadGrooveRequestRecord(double MajorDiameterMillimetres, double PitchMillimetres,
    ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for an inch buttress cutting groove.</summary>
/// <param name="MajorDiameterInches">The nominal diameter in inches.</param>
/// <param name="ThreadsPerInch">The number of threads per inch.</param>
/// <param name="Side">The thread side.</param>
/// <param name="ToleranceClass">An optional H28 class name: <c>1</c>, <c>2</c> or <c>3</c>.</param>
public readonly record struct InchButtressThreadGrooveRequestRecord(double MajorDiameterInches, double ThreadsPerInch,
    ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for a metric buttress cutting groove.</summary>
/// <param name="MajorDiameterMillimetres">The nominal diameter in millimetres.</param>
/// <param name="PitchMillimetres">The axial pitch in millimetres.</param>
/// <param name="Side">The thread side.</param>
/// <param name="ToleranceClass">A requested class name. The metric buttress source provides no classes.</param>
public readonly record struct MetricButtressThreadGrooveRequestRecord(double MajorDiameterMillimetres, double PitchMillimetres,
    ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A fit of a Whitworth thread, with the side the fit applies to.</summary>
/// <param name="Name">The handbook fit name used by the catalogue, such as <c>close (class 3)</c>.</param>
/// <param name="Side">The side whose size limits define the fit.</param>
public readonly record struct WhitworthThreadFitRecord(string Name, ThreadSideRecord Side);

/// <summary>A request for a listed BSW, BSF or BA cutting groove.</summary>
/// <param name="Designation">The catalogue designation.</param>
/// <param name="Side">The side to cut.</param>
/// <param name="Fit">The optional Whitworth fit. BA has no handbook fits.</param>
public readonly record struct WhitworthThreadGrooveRequestRecord(string Designation, ThreadSideRecord Side, WhitworthThreadFitRecord? Fit = null);

/// <summary>A request for a listed ISO G, R, Rc or Rp cutting groove.</summary>
/// <param name="Designation">The ISO pipe catalogue designation.</param>
/// <param name="Side">The side to cut.</param>
/// <param name="ToleranceClass">The optional ISO class name used for a parallel-thread fit.</param>
public readonly record struct IsoPipeThreadGrooveRequestRecord(string Designation, ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for a listed American pipe cutting groove.</summary>
/// <param name="Designation">The H28 pipe catalogue designation.</param>
/// <param name="Side">The side to cut.</param>
/// <param name="ToleranceClass">An optional parallel thread class, such as <c>2A</c> or <c>internal</c>.</param>
public readonly record struct AmericanPipeThreadGrooveRequestRecord(string Designation, ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A request for a hose cutting groove published by the aggregate catalogue.</summary>
/// <param name="Designation">The listed NPSH hose designation.</param>
/// <param name="Side">The side to cut.</param>
/// <param name="ToleranceClass">The optional handbook class <c>nipple</c> or <c>coupling</c>.</param>
public readonly record struct HoseThreadGrooveRequestRecord(string Designation, ThreadSideRecord Side, string? ToleranceClass = null);

/// <summary>A basic groove between teeth, with radii in millimetres and flank angles in radians.</summary>
/// <remarks>A null taper describes a parallel thread. The radii of a tapered groove are measured at its gauge plane.</remarks>
public readonly record struct ThreadGrooveRecord(ThreadSideRecord Side, double NegativeFlankRadians, double PositiveFlankRadians,
    double CrestRadius, double CrestFlatWidth, double RootRadius, double EngagementDepth, double Pitch,
    double? TaperOnDiameter = null, double? GaugeLength = null, double? ThreadLength = null);

/// <summary>A groove cutter's directed corners in radius and axial position, and its axial width furthest into the air.</summary>
public sealed record ThreadGrooveSectionRecord(ImmutableArray<Coordinate2> Corners, double AxialWidth);

/// <summary>The reason a portable thread groove could not be made.</summary>
public enum ThreadGrooveRefusalKindRecord
{
    /// <summary>A dimension is not finite.</summary>
    Nonfinite,
    /// <summary>A dimension lies outside its permitted interval.</summary>
    OutOfRange,
    /// <summary>The designation or the resulting geometry is invalid.</summary>
    Invalid,
    /// <summary>The designation or the requested table value is unavailable.</summary>
    NotFound,
    /// <summary>A numeric value in the designation could not be represented.</summary>
    Arithmetic,
    /// <summary>The specified class is unavailable for the thread size or profile.</summary>
    ClassNotOffered,
}

/// <summary>An invalid thread groove request with its parameter, range or diagnostic detail.</summary>
public sealed record ThreadGrooveRefusalRecord(ThreadGrooveRefusalKindRecord Kind, string? ParameterName = null, double? Value = null,
    double? ExclusiveMinimum = null, double? InclusiveMaximum = null, string? Detail = null);
