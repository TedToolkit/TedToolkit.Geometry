using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    /// <summary>Builds a welded B-rep mesh for geometric analysis or mesh export.</summary>
    /// <param name="record">The portable body. All faces and lower-dimensional geometry are included.</param>
    /// <param name="specification">The chord error, side length and triangle angle criteria.</param>
    /// <param name="modelSize">The body's bounding box diagonal in model units, used to set the chord error floor.</param>
    /// <param name="maximumSideLengthAt">An optional model-space size field. Positive finite results tighten the
    /// active side target. The function should return the same result for repeated evaluations at a point.</param>
    /// <returns>A mesh with shared B-rep edge vertices and any approximation or shaping limits encountered.</returns>
    /// <remarks>Both planar and curved faces are refined against the active targets. Sharp boundary corners can
    /// retain angles below the requested minimum. The effective chord error is at least one millionth of a positive model size.</remarks>
    /// <exception cref="ArgumentNullException">The record or specification is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model size is infinite and positive.</exception>
    /// <exception cref="ArgumentException">The B-rep cannot be reconstructed.</exception>
    /// <exception cref="NotSupportedException">A face has an unsupported chart.</exception>
    /// <exception cref="ArithmeticException">An edge cannot be evaluated with finite values.</exception>
    public static BrepMesh CreateMesh(BrepRecord record, BrepMeshSpecification specification, double modelSize,
        Func<Point3d, double>? maximumSideLengthAt = null)
    {
        ArgumentNullException.ThrowIfNull(specification);
        var chord = new MeshTolerance(specification.ChordTolerance).ToOptions(modelSize).ChordTolerance;
        var options = new BrepTessellationOptions(chord, maximumEdgeLength: specification.MaximumSideLength)
        {
            UseFaceSizing = true,
            UseQualityMeshSizing = true,
            MinimumTriangleAngleRadians = specification.MinimumAngleRadians,
            MaximumEdgeLengthAt = maximumSideLengthAt,
        };
        return TessellateAll(record, options);
    }
}
