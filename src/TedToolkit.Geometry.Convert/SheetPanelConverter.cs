using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts between portable sheet panel charts and geometry.</summary>
public static class SheetPanelConverter
{
    /// <summary>Copies an authored panel chart into the kernel.</summary>
    /// <param name="surface">The portable chart definition.</param>
    /// <returns>The matching kernel chart definition.</returns>
    /// <exception cref="ArgumentException">The surface record is invalid or unsupported.</exception>
    public static SheetPanelSurface ToKernel(SheetPanelSurfaceRecord surface) => surface switch
    {
        SheetPanelSurfaceRecord.Plane => new SheetPanelSurface.Plane(),
        SheetPanelSurfaceRecord.Cylinder cylinder => new SheetPanelSurface.Cylinder(cylinder.Radius, cylinder.MaterialInward),
        SheetPanelSurfaceRecord.Cone cone => new SheetPanelSurface.Cone(cone.HalfAngleRadians, cone.MaterialInward),
        _ => throw new ArgumentException("The sheet panel surface record is unsupported.", nameof(surface)),
    };

    /// <summary>Copies an authored panel chart into its portable representation.</summary>
    /// <param name="surface">The kernel chart definition.</param>
    /// <returns>The matching portable chart definition.</returns>
    /// <exception cref="ArgumentException">The surface is invalid or unsupported.</exception>
    public static SheetPanelSurfaceRecord ToRecord(SheetPanelSurface surface) => surface switch
    {
        SheetPanelSurface.Plane => new SheetPanelSurfaceRecord.Plane(),
        SheetPanelSurface.Cylinder cylinder => new SheetPanelSurfaceRecord.Cylinder(cylinder.Radius, cylinder.MaterialInward),
        SheetPanelSurface.Cone cone => new SheetPanelSurfaceRecord.Cone(cone.HalfAngleRadians, cone.MaterialInward),
        _ => throw new ArgumentException("The sheet panel surface is unsupported.", nameof(surface)),
    };

    /// <summary>Copies developed geometry and its source indices into a portable record.</summary>
    public static DevelopedSheetPanelRecord ToRecord(DevelopedSheetPanel panel)
    {
        ArgumentNullException.ThrowIfNull(panel);
        return new(PlanarProfileConverter.ToRecord(panel.Region), panel.SourceSegments)
        {
            RipJoints = panel.RipJoints.IsDefault ? [] : panel.RipJoints,
        };
    }

    /// <summary>Reads a portable developed panel with its source segment indices.</summary>
    public static DevelopedSheetPanel ToKernel(DevelopedSheetPanelRecord panel)
    {
        ArgumentNullException.ThrowIfNull(panel);
        return new(PlanarProfileConverter.ToKernel(panel.Region), panel.SourceSegments.IsDefault ? [] : panel.SourceSegments)
        {
            RipJoints = panel.RipJoints.IsDefault ? [] : panel.RipJoints,
        };
    }
}
