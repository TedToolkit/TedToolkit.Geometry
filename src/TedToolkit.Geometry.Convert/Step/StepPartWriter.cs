// Adapts SolidCore's single-part AP242 export in solidcore-step/src/write/product.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>A named B-rep in the exported part's coordinate system.</summary>
/// <param name="Record">The geometry and topology, in millimeters.</param>
/// <param name="Name">The name written on the body's solids and surface model.</param>
/// <param name="DistanceUncertaintyMillimeters">An optional body-wide uncertainty combined with the vertex tolerances.</param>
public sealed record StepPartBody(BrepRecord Record, string Name = "", double DistanceUncertaintyMillimeters = 0)
{
    /// <summary>Gets the optional surface color for each emitted solid and the surface model.</summary>
    public StepSurfaceColor? Color { get; init; }

    /// <summary>Gets the authored surface colors of individual record faces, in input order.</summary>
    /// <remarks>A face without an emitted STEP instance has no style attachment.</remarks>
    public ImmutableArray<StepFaceColor> FaceColors { get; init; } = [];

    /// <summary>Gets the optional AP242 presentation layer name for the body's solids and surface model.</summary>
    /// <remarks>Leading and trailing whitespace is removed. A blank name leaves the body unassigned.</remarks>
    public string? LayerName { get; init; }
}

/// <summary>The exported AP242 exchange and the correspondence to its input bodies.</summary>
/// <param name="Text">The complete Part 21 exchange text.</param>
/// <param name="ShapeRepresentationId">The product's root shape representation instance.</param>
/// <param name="Bodies">The representation items and primary face IDs in input body order.</param>
public sealed record StepPartExport(string Text, ulong ShapeRepresentationId, ImmutableArray<StepBrepItems> Bodies);

/// <summary>Writes the geometry of one part to a STEP AP242 exchange.</summary>
public static class StepPartWriter
{
    /// <summary>Writes the named bodies of one part and returns their emitted topology IDs.</summary>
    /// <param name="bodies">The bodies in part coordinates. An empty record keeps its place in the result.</param>
    /// <param name="header">Optional file metadata, part number and revision. The writer supplies the AP242 schema and implementation level.</param>
    /// <param name="partName">Optional product name. The file name without its STEP extension supplies the default.</param>
    /// <returns>The exchange text and instance IDs.</returns>
    /// <exception cref="ArgumentException">The inputs are invalid or contain no faces.</exception>
    /// <exception cref="NotSupportedException">A body has no supported STEP representation.</exception>
    public static StepPartExport Write(ReadOnlySpan<StepPartBody> bodies, StepHeader? header = null, string? partName = null)
    {
        var name = PartName(header, partName);
        var product = new StepAssemblyProduct(name, [.. bodies])
        {
            PartNumber = header is null ? "" : header.PartNumber,
            Revision = header is null ? "" : header.Revision,
        };
        var exported = StepAssemblyWriter.Write([product], 0, header);
        return new(exported.Text, exported.RootShapeRepresentationId, exported.Products[0]!.Bodies);
    }

    /// <summary>Writes indexed polygonal bodies of one part to a STEP AP242 exchange.</summary>
    /// <param name="bodies">The faceted bodies in part coordinates and millimeters.</param>
    /// <param name="mode">Whether open boundaries and multiple shells are permitted.</param>
    /// <param name="header">Optional file metadata, part number and revision. The writer supplies the AP242 schema.</param>
    /// <param name="partName">Optional product name. The file name without its STEP extension supplies the default.</param>
    /// <returns>The complete exchange and the emitted faceted item and face IDs in input order.</returns>
    /// <exception cref="ArgumentException">The body list is empty or a body is invalid for the chosen mode.</exception>
    public static StepPartExport WriteFaceted(ReadOnlySpan<StepFacetedBody> bodies,
        StepFacetedMode mode = StepFacetedMode.RequireClosedShell, StepHeader? header = null, string? partName = null) =>
        StepAssemblyWriter.WriteFacetedPart(bodies, mode, header, PartName(header, partName));

    private static string PartName(StepHeader? header, string? requested) =>
        requested ?? StripSuffix(StripSuffix(header?.FileName ?? "", ".step"), ".stp");

    private static string StripSuffix(string name, string suffix)
    {
        while (name.EndsWith(suffix, StringComparison.OrdinalIgnoreCase))
            name = name[..^suffix.Length];
        return name;
    }
}
