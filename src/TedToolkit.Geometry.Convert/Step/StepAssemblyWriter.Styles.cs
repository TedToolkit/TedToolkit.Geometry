// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/write/product.rs::style and products_with_face_names.

using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>A surface color and opacity to be authored in a STEP exchange.</summary>
/// <param name="Red">The red sRGB component, from zero to one.</param>
/// <param name="Green">The green sRGB component, from zero to one.</param>
/// <param name="Blue">The blue sRGB component, from zero to one.</param>
/// <param name="Opacity">The opacity, from zero (invisible) to one (opaque).</param>
/// <param name="Name">The optional authored color name. An empty string means unnamed.</param>
public sealed record StepSurfaceColor(float Red, float Green, float Blue, float Opacity = 1, string Name = "");

/// <summary>An authored color for a specific face of the input B-rep record.</summary>
/// <param name="FaceIndex">The zero-based index in the record's face table.</param>
/// <param name="Color">The face's own surface color and opacity.</param>
public readonly record struct StepFaceColor(int FaceIndex, StepSurfaceColor Color);

public static partial class StepAssemblyWriter
{
    private static void ValidateBodyColors(StepPartBody body)
    {
        if (body.Color is { } color)
            ValidateColor(color);
        foreach (var face in body.FaceColors.AsSpan())
            ValidateColor(face.Color);

        foreach (var face in body.FaceColors.AsSpan())
            if ((uint)face.FaceIndex >= (uint)body.Record.Faces.Length)
                throw new ArgumentException($"STEP export of '{body.Name}': face color index {face.FaceIndex} is outside the record's face table.");

        void ValidateColor(StepSurfaceColor? value)
        {
            if (value is null || value.Name is null ||
                !(value.Red is >= 0 and <= 1 && value.Green is >= 0 and <= 1 &&
                  value.Blue is >= 0 and <= 1 && value.Opacity is >= 0 and <= 1))
                throw new ArgumentException($"STEP export of '{body.Name}': a color requires a nonnull name and components and opacity from 0 to 1.");
        }
    }

    private static void AddBodyStyles(StepPart21Writer writer, StepPartBody body, StepBrepItems items, List<ulong> styled)
    {
        if (body.Color is { } color)
        {
            foreach (var solid in items.Solids)
                styled.Add(AddSurfaceStyle(writer, solid, color));
            if (items.SurfaceModel is { } surface)
                styled.Add(AddSurfaceStyle(writer, surface, color));
        }

        foreach (var face in body.FaceColors.AsSpan())
        {
            var id = items.Faces[face.FaceIndex];
            if (id != 0)
                styled.Add(AddSurfaceStyle(writer, id, face.Color));
        }
    }

    private static ulong AddSurfaceStyle(StepPart21Writer writer, ulong item, StepSurfaceColor color)
    {
        var rgb = writer.AddShared("COLOUR_RGB", new Text(color.Name), new Real(color.Red), new Real(color.Green), new Real(color.Blue));
        var areaColor = writer.AddShared("FILL_AREA_STYLE_COLOUR", Empty, new Reference(rgb));
        var area = writer.AddShared("FILL_AREA_STYLE", Empty, References([areaColor]));
        var fill = writer.AddShared("SURFACE_STYLE_FILL_AREA", new Reference(area));

        // Transparency belongs to the rendering property list, not directly to the surface side style.
        ulong[] sides = [fill];
        if (color.Opacity < 1)
        {
            var transparency = writer.AddShared("SURFACE_STYLE_TRANSPARENT", new Real(Math.Clamp(1.0 - color.Opacity, 0, 1)));
            var rendering = writer.AddShared("SURFACE_STYLE_RENDERING_WITH_PROPERTIES", new Enumeration("NORMAL_SHADING"),
                new Reference(rgb), References([transparency]));
            sides = [fill, rendering];
        }
        var side = writer.AddShared("SURFACE_SIDE_STYLE", Empty, References(sides));
        var usage = writer.AddShared("SURFACE_STYLE_USAGE", new Enumeration("BOTH"), new Reference(side));
        var assignment = writer.AddShared("PRESENTATION_STYLE_ASSIGNMENT", References([usage]));
        return writer.AddDistinct("STYLED_ITEM", new Text("color"), References([assignment]), new Reference(item));
    }
}
