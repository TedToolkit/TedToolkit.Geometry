// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the authored analytic records in solidcore-record/src/step/geom.rs.

namespace TedToolkit.Geometry.Record.Step;

/// <summary>An authored STEP local placement, with a scaled origin and optional direction ratios.</summary>
/// <param name="Origin">The location in millimeters or the chart's converted units.</param>
/// <param name="Axis">The supplied Z ratios, or null when omitted or defined by the 2D placement.</param>
/// <param name="ReferenceDirection">The supplied X ratios, or null when omitted.</param>
public readonly record struct StepPlacementRecord(Coordinate3 Origin, Coordinate3? Axis, Coordinate3? ReferenceDirection);

/// <summary>An authored STEP axis-one placement.</summary>
/// <param name="Origin">The location in millimeters.</param>
/// <param name="Direction">The supplied direction ratios, or null when omitted.</param>
public readonly record struct StepAxisRecord(Coordinate3 Origin, Coordinate3? Direction);

/// <summary>An authored STEP vector before kernel normalization.</summary>
/// <param name="Orientation">The unscaled direction ratios.</param>
/// <param name="Magnitude">The positive magnitude as written in the exchange.</param>
/// <param name="Scale">The unit factor to apply to each normalized component times the magnitude.</param>
public readonly record struct StepVectorRecord(Coordinate3 Orientation, double Magnitude, Coordinate3 Scale);

/// <summary>An analytic STEP curve in its authored parameterization.</summary>
public abstract record StepAnalyticCurveRecord
{
    private StepAnalyticCurveRecord() { }

    /// <summary>An unbounded line with an authored vector.</summary>
    public sealed record Line(Coordinate3 Origin, StepVectorRecord Vector) : StepAnalyticCurveRecord;

    /// <summary>A circle with a positive radius in the converted coordinate space.</summary>
    public sealed record Circle(StepPlacementRecord Placement, double Radius) : StepAnalyticCurveRecord;

    /// <summary>An ellipse with two authored positive semiaxes, in file order.</summary>
    public sealed record Ellipse(StepPlacementRecord Placement, double FirstSemiaxis, double SecondSemiaxis) : StepAnalyticCurveRecord;

    /// <summary>A parabola with a nonzero signed focal distance.</summary>
    public sealed record Parabola(StepPlacementRecord Placement, double FocalDistance) : StepAnalyticCurveRecord;

    /// <summary>A hyperbola with positive real and imaginary semiaxes.</summary>
    public sealed record Hyperbola(StepPlacementRecord Placement, double Semiaxis, double ImaginarySemiaxis) : StepAnalyticCurveRecord;
}

/// <summary>An analytic STEP surface in millimeters and radians, with its authored placement.</summary>
public abstract record StepAnalyticSurfaceRecord(StepPlacementRecord Placement)
{
    /// <summary>An unbounded plane.</summary>
    public sealed record Plane(StepPlacementRecord Placement) : StepAnalyticSurfaceRecord(Placement);

    /// <summary>A cylinder with positive radius.</summary>
    public sealed record Cylinder(StepPlacementRecord Placement, double Radius) : StepAnalyticSurfaceRecord(Placement);

    /// <summary>A cone with its radius at the placement and signed half angle.</summary>
    public sealed record Cone(StepPlacementRecord Placement, double RadiusAtOrigin, double HalfAngleRadians)
        : StepAnalyticSurfaceRecord(Placement);

    /// <summary>A sphere with positive radius.</summary>
    public sealed record Sphere(StepPlacementRecord Placement, double Radius) : StepAnalyticSurfaceRecord(Placement);

    /// <summary>A toroidal surface with its signed major radius and optional degenerate-region selection.</summary>
    public sealed record Torus(StepPlacementRecord Placement, double MajorRadius, double MinorRadius, bool? SelectOuter)
        : StepAnalyticSurfaceRecord(Placement);
}
