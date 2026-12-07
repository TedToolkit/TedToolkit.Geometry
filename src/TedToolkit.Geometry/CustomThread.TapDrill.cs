// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the custom thread drill dimensions in solidcore/src/threads/catalogue.rs.

namespace TedToolkit.Geometry;

/// <summary>A custom thread's basic tap-drill diameter and ordered diameter range, in millimetres.</summary>
/// <remarks>The range spans the exact internal minor diameter and its value rounded to 0.001 mm.</remarks>
public readonly record struct CustomThreadTapDrill(double Diameter, double MinimumDiameter, double MaximumDiameter);

public sealed partial class CustomThread
{
    /// <summary>Gets the drill diameter for the internal thread's basic minor diameter.</summary>
    /// <returns>True when the rounded drill diameter is positive. Otherwise the refusal explains why the drill cannot be made.</returns>
    public bool TryGetBasicTapDrill(out CustomThreadTapDrill drill, out CustomThreadRefusal refusal)
    {
        var minorDiameter = Dimensions.InternalMinorDiameter;
        var diameter = Math.Round(minorDiameter * 1000, MidpointRounding.AwayFromZero) / 1000;
        if (diameter > 0)
        {
            drill = new(diameter, Math.Min(minorDiameter, diameter), Math.Max(minorDiameter, diameter));
            refusal = default;
            return true;
        }
        drill = default;
        refusal = Invalid("the tap drill would not be a diameter above zero");
        return false;
    }
}
