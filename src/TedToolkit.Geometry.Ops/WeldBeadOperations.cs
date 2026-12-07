// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exposes portable exact weld bead geometry adapted from SolidCore. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Measures and constructs portable weld bead sections.</summary>
public static partial class WeldBeadOperations
{
    /// <summary>Measures a weld bead section that clears both support faces.</summary>
    /// <param name="rails">The reference wedge and portable rail dimensions.</param>
    /// <param name="sagitta">The signed height over the chord. Zero makes a straight section.</param>
    /// <param name="measured">The portable section measurements on success.</param>
    /// <param name="failure">The failed check and any retry fit.</param>
    /// <returns>True when the section satisfies its face clearances.</returns>
    public static bool TryMeasureSection(ExactChamferRecord rails, double sagitta, out WeldBeadSectionMeasureRecord measured,
        out WeldBeadSectionFailure failure)
    {
        measured = default;
        if (!WeldBeadSection.TryCreate(BrepConverter.ReadChamfer(rails), sagitta, out var section, out failure))
            return false;
        var (first, second) = section.ToeAnglesRadians;
        measured = new(section.Chord, first, second, section.GetSagittaLimit(true), section.GetSagittaLimit(false),
            section.ConvexOverhangLimit, section.GetThroat(), section.GetArea());
        return true;
    }

    /// <summary>Constructs the exact rational arc between the toes of a weld bead section.</summary>
    /// <param name="first">The first toe point.</param>
    /// <param name="second">The second toe point.</param>
    /// <param name="along">The joint's direction, normal to the transverse plane.</param>
    /// <param name="outward">A vector pointing to the positive sagitta side.</param>
    /// <param name="sagitta">The signed height above the chord.</param>
    /// <param name="arc">The circular support, sweep and rational control row on success.</param>
    /// <returns>True when the inputs define a finite spatial arc convertible to two rational quadratic spans.</returns>
    public static bool TryCreateArc(Coordinate3 first, Coordinate3 second, Coordinate3 along, Coordinate3 outward, double sagitta,
        [NotNullWhen(true)] out WeldBeadArcRecord? arc)
    {
        arc = null;
        if (!WeldBeadGeometry.TryCreateArc(new(first.X, first.Y, first.Z), new(second.X, second.Y, second.Z),
                new(along.X, along.Y, along.Z), new(outward.X, outward.Y, outward.Z), sagitta, out var geometry) ||
            geometry.EndAngleRadians >= Math.Tau || geometry.EndAngleRadians <= 0 || geometry.Circle.Radius <= 0)
            return false;
        var (controls, weights) = WeldBeadGeometry.GetRationalRow(geometry);
        arc = new(FrameConverter.ToRecord(geometry.Circle.Frame), geometry.Circle.Radius, geometry.EndAngleRadians,
            [.. controls.Select(point => new Coordinate3(point.X, point.Y, point.Z))], weights);
        return true;
    }
}
