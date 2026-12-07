// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the authored style records in solidcore-record/src/step/product.rs.

using System.Collections.Immutable;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>Represents three color components from a STEP style record.</summary>
/// <param name="Red">The red component.</param>
/// <param name="Green">The green component.</param>
/// <param name="Blue">The blue component.</param>
public readonly record struct StepRgb(double Red, double Green, double Blue);

/// <summary>Represents a color declared by a STEP style.</summary>
public abstract record StepStyleColor
{
    private StepStyleColor() { }

    /// <summary>Represents a <c>COLOUR_RGB</c> entity.</summary>
    /// <param name="Name">The decoded name, or an empty string when absent.</param>
    /// <param name="Components">The finite authored components without clamping to the interval from zero to one.</param>
    public sealed record Rgb(string Name, StepRgb Components) : StepStyleColor;

    /// <summary>Represents a <c>DRAUGHTING_PRE_DEFINED_COLOUR</c> entity.</summary>
    /// <param name="Name">The decoded name, or an empty string when absent.</param>
    /// <param name="Components">The prescribed components for a recognized name, or <see langword="null"/> for an unknown name.</param>
    public sealed record Predefined(string Name, StepRgb? Components) : StepStyleColor;
}

/// <summary>Identifies the side addressed by a STEP surface style.</summary>
public enum StepSurfaceStyleSide
{
    /// <summary>Both sides. Unrecognized or missing side values use this default.</summary>
    Both,
    /// <summary>The positive side.</summary>
    Positive,
    /// <summary>The negative side.</summary>
    Negative,
}

/// <summary>Represents the supported fields of a <c>SURFACE_STYLE_USAGE</c>.</summary>
/// <param name="Side">The addressed side.</param>
/// <param name="Fill">The first recognized fill color, or <see langword="null"/> when absent.</param>
/// <param name="Rendering">The first recognized rendering color, or <see langword="null"/> when absent.</param>
/// <param name="Transparency">The authored transparency value, or <see langword="null"/> when absent.</param>
public sealed record StepSurfaceStyle(StepSurfaceStyleSide Side, StepStyleColor? Fill, StepStyleColor? Rendering,
    double? Transparency);

/// <summary>Represents one authored STEP style attachment and its supported metadata.</summary>
/// <param name="EntityId">The original styled-item instance ID.</param>
/// <param name="Name">The decoded name, or an empty string when absent.</param>
/// <param name="ItemId">The instance ID of the styled item, such as a body, face, or mapped item.</param>
/// <param name="OverridesId">The authored override reference, or <see langword="null"/> when absent.</param>
/// <param name="SurfaceStyles">The surface styles in reference order.</param>
/// <param name="CurveColors">The recognized curve colors in reference order.</param>
public sealed record StepStyledItem(ulong EntityId, string Name, ulong ItemId, ulong? OverridesId,
    ImmutableArray<StepSurfaceStyle> SurfaceStyles, ImmutableArray<StepStyleColor> CurveColors);

public sealed partial class StepProductStructure
{
    private sealed partial class Reader
    {
        private const double StyleNumberLimit = 1e9;

        private ImmutableArray<StepStyledItem> ReadStyles()
        {
            var styles = ImmutableArray.CreateBuilder<StepStyledItem>();
            foreach (var entity in exchange.Entities.Values)
            {
                if (entity.Name == "STYLED_ITEM" && entity.Records.Length == 1 ||
                    entity.Name is "OVER_RIDING_STYLED_ITEM" or "CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM")
                {
                    try
                    {
                        styles.Add(ReadStyle(entity));
                    }
                    catch (FormatException error)
                    {
                        throw new FormatException($"styled item #{entity.Id}: {error.Message}", error);
                    }
                }
            }
            return styles.ToImmutable();
        }

        private StepStyledItem ReadStyle(StepEntity entity)
        {
            var parameters = entity.Parameters;
            var item = ReadStyleReference(parameters.ElementAtOrDefault(2), "styled item");
            var overrides = entity.Name == "STYLED_ITEM" ? null : (parameters.ElementAtOrDefault(3) as Reference)?.Id;
            _ = RequireStyleEntity(item);
            if (overrides is ulong id)
                _ = RequireStyleEntity(id);

            var surface = ImmutableArray.CreateBuilder<StepSurfaceStyle>();
            var curve = ImmutableArray.CreateBuilder<StepStyleColor>();
            foreach (var style in ReadStyleReferences(parameters.ElementAtOrDefault(1), "styled item styles"))
                AddStyle(style, nested: false);
            return new(entity.Id, ReadStyleName(parameters), item, overrides, surface.ToImmutable(), curve.ToImmutable());

            void AddStyle(ulong id, bool nested)
            {
                var entry = RequireStyleEntity(id);
                switch (entry.Name)
                {
                    // The exchange expands a single assignment layer, including an assignment by context.
                    case "PRESENTATION_STYLE_ASSIGNMENT" or "PRESENTATION_STYLE_BY_CONTEXT" when !nested:
                        foreach (var child in ReadStyleReferences(entry.Parameters.FirstOrDefault(), "presentation style assignment"))
                            AddStyle(child, nested: true);
                        break;
                    case "SURFACE_STYLE_USAGE":
                        surface.Add(ReadSurfaceStyle(entry));
                        break;
                    case "CURVE_STYLE" when entry.Parameters.ElementAtOrDefault(3) is Reference color &&
                                            ReadStyleColor(color.Id) is { } curveColor:
                        curve.Add(curveColor);
                        break;
                }
            }
        }

        private StepSurfaceStyle ReadSurfaceStyle(StepEntity usage)
        {
            var side = usage.Parameters.FirstOrDefault() switch
            {
                Enumeration { Name: "POSITIVE" } => StepSurfaceStyleSide.Positive,
                Enumeration { Name: "NEGATIVE" } => StepSurfaceStyleSide.Negative,
                _ => StepSurfaceStyleSide.Both,
            };
            var sideStyle = RequireStyleEntity(ReadStyleReference(usage.Parameters.ElementAtOrDefault(1), "surface style usage"));
            if (sideStyle.Name != "SURFACE_SIDE_STYLE")
                return new(side, null, null, null);

            StepStyleColor? fill = null;
            StepStyleColor? rendering = null;
            double? transparency = null;
            foreach (var id in ReadStyleReferences(sideStyle.Parameters.ElementAtOrDefault(1), "surface side style"))
            {
                var element = RequireStyleEntity(id);
                var parameters = element.Parameters;
                switch (element.Name)
                {
                    case "SURFACE_STYLE_FILL_AREA" when fill is null:
                        var area = RequireStyleEntity(ReadStyleReference(parameters.FirstOrDefault(), "surface style fill area"));
                        foreach (var colorId in ReadStyleReferences(area.Parameters.ElementAtOrDefault(1), "fill area style"))
                        {
                            var entry = RequireStyleEntity(colorId);
                            if (entry.Name == "FILL_AREA_STYLE_COLOUR" &&
                                ReadStyleColor(ReadStyleReference(entry.Parameters.ElementAtOrDefault(1), "fill colour")) is { } color)
                            {
                                fill = color;
                                break;
                            }
                        }
                        break;
                    case "SURFACE_STYLE_RENDERING" or "SURFACE_STYLE_RENDERING_WITH_PROPERTIES" when rendering is null:
                        rendering = ReadStyleColor(ReadStyleReference(parameters.ElementAtOrDefault(1), "surface rendering colour"));
                        if (element.Name == "SURFACE_STYLE_RENDERING_WITH_PROPERTIES")
                            foreach (var property in ReadStyleReferences(parameters.ElementAtOrDefault(2), "rendering properties"))
                            {
                                var entry = RequireStyleEntity(property);
                                if (entry.Name != "SURFACE_STYLE_TRANSPARENT")
                                    continue;
                                transparency = ReadStyleNumber(entry.Parameters.FirstOrDefault(), "transparency");
                                break;
                            }
                        break;
                }
            }
            return new(side, fill, rendering, transparency);
        }

        private StepStyleColor? ReadStyleColor(ulong id)
        {
            var entity = RequireStyleEntity(id);
            var parameters = entity.Parameters;
            var name = ReadStyleName(parameters);
            return entity.Name switch
            {
                "COLOUR_RGB" => new StepStyleColor.Rgb(name, new(ReadStyleNumber(parameters.ElementAtOrDefault(1), "red"),
                    ReadStyleNumber(parameters.ElementAtOrDefault(2), "green"), ReadStyleNumber(parameters.ElementAtOrDefault(3), "blue"))),
                "DRAUGHTING_PRE_DEFINED_COLOUR" => new StepStyleColor.Predefined(name, PredefinedRgb(name)),
                _ => null,
            };
        }

        private static StepRgb? PredefinedRgb(string name) => name switch
        {
            "red" => new(1, 0, 0),
            "green" => new(0, 1, 0),
            "blue" => new(0, 0, 1),
            "yellow" => new(1, 1, 0),
            "magenta" => new(1, 0, 1),
            "cyan" => new(0, 1, 1),
            "black" => new(0, 0, 0),
            "white" => new(1, 1, 1),
            _ => null,
        };

        private StepEntity RequireStyleEntity(ulong id) => exchange.Entities.TryGetValue(id, out var entity) ? entity :
            throw new FormatException($"missing entity #{id}");

        private static ulong ReadStyleReference(StepParameter? parameter, string field) => parameter is Reference reference ? reference.Id :
            throw new FormatException($"{field}: expected a reference");

        private static IEnumerable<ulong> ReadStyleReferences(StepParameter? parameter, string field) => parameter is List list ?
            list.Items.OfType<Reference>().Select(reference => reference.Id) : throw new FormatException($"{field}: expected a list");

        private static string ReadStyleName(ImmutableArray<StepParameter> parameters) => (parameters.FirstOrDefault() as Text)?.Value ?? "";

        private static double ReadStyleNumber(StepParameter? parameter, string field) =>
            parameter?.AsNumber() is double value && Math.Abs(value) < StyleNumberLimit ? value :
                throw new FormatException($"{field}: expected a number");
    }
}
