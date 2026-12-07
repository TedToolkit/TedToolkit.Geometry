// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts mixed corner exchange in SolidCore's surface/procedural_blend/convert.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

public static partial class SurfaceConverter
{
    private static MixedCornerSurfaceRecord WriteMixedCorner(MixedCornerSurface3d surface) =>
        new(WriteMixedCornerDefinition(surface.Definition), WriteSpline(surface.Surface));

    internal static MixedCornerDefinitionRecord WriteMixedCornerDefinition(MixedCornerDefinition3d definition) =>
        new MixedCornerDefinitionRecord(WriteSpline(definition.ConvexRound), WriteSpline(definition.ConcaveRound), WritePlane(definition.CommonPlane),
            [.. definition.Ribbons.Select(WriteRibbon)], WriteCornerCurve(definition.RoundParameters), definition.RoundIndex,
            definition.TrimSide, definition.ConicSide, definition.Transposed, definition.Tolerance) { IsChamfer = definition.IsChamfer };

    private static MixedCornerRibbonRecord WriteRibbon(MixedCornerRibbon ribbon) =>
        new(WriteCornerCurve(ribbon.Boundary), ribbon.Direction is { } direction ? WriteCornerCurve(direction) : null,
            ribbon.AlternateTangent is { } tangent ? WriteCornerCurve(tangent) : null,
            new(Write(ribbon.Start.Coefficients), Write(ribbon.Start.Derivatives)),
            new(Write(ribbon.End.Coefficients), Write(ribbon.End.Derivatives)));

    private static HomogeneousSplineCurveRecord WriteCornerCurve(HomogeneousBSplineCurve curve) =>
        new(curve.Degree, Write(curve.ControlPoints), [.. curve.Knots]);

    private static MixedCornerSurface3d ReadMixedCorner(MixedCornerSurfaceRecord surface)
    {
        surface.ValidateStructure();
        try
        {
            return MixedCornerSurface3d.Rebuild(ReadMixedCornerDefinition(surface.Definition), ReadSpline(surface.Form));
        }
        catch (ArithmeticException error)
        {
            throw new ArgumentException("The mixed corner rule cannot be certified.", nameof(surface), error);
        }
    }

    internal static MixedCornerDefinition3d ReadMixedCornerDefinition(MixedCornerDefinitionRecord definition)
    {
        definition.ValidateStructure();
        return new(ReadSpline(definition.ConvexRound), ReadSpline(definition.ConcaveRound),
            ReadPlane(definition.CommonPlane), [.. definition.Ribbons.Select(ReadRibbon)], ReadCornerCurve(definition.RoundParameters),
            definition.RoundIndex, definition.TrimSide, definition.ConicSide, definition.Transposed, definition.Tolerance)
            { IsChamfer = definition.IsChamfer };
    }

    private static MixedCornerRibbon ReadRibbon(MixedCornerRibbonRecord ribbon) =>
        new(ReadCornerCurve(ribbon.Boundary), ribbon.Direction is { } direction ? ReadCornerCurve(direction) : null,
            ribbon.AlternateTangent is { } tangent ? ReadCornerCurve(tangent) : null,
            new(ReadVector(ribbon.Start.Coefficients), ReadVector(ribbon.Start.Derivatives)),
            new(ReadVector(ribbon.End.Coefficients), ReadVector(ribbon.End.Derivatives)));

    private static HomogeneousBSplineCurve ReadCornerCurve(HomogeneousSplineCurveRecord curve) =>
        new(curve.Degree, Read(curve.Controls), curve.Knots.AsSpan());
}
