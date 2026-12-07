namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds a single-sheet face through the supplied section blend definition.</summary>
    /// <param name="definition">The ordered section frames, boundary conditions and motions.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for the sheet's boundary topology.</param>
    /// <returns>A spline sheet retaining the definition alongside its control net.</returns>
    /// <exception cref="ArgumentNullException">The definition is null.</exception>
    /// <exception cref="ArgumentException">The definition or tolerance is invalid.</exception>
    public static Brep CreateSectionBlendSheet(SectionBlendDefinition definition, double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(definition);
        return CreateSurfaceSheetCore(definition.Rebuild(), null, definition, tolerance, false, null, out _);
    }
}
