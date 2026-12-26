using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Captures indexed control displacements on one editable face of a portable body.</summary>
    /// <param name="body">The portable body containing the face.</param>
    /// <param name="face">The face whose editable control surface supplies the normalized basis.</param>
    /// <param name="moves">Control indices and displacements in model units, accumulated in order.</param>
    /// <param name="locks">The continuity rows held along each side of the editable net.</param>
    /// <returns>The immutable field, with normalized knots and V varying fastest.</returns>
    /// <inheritdoc cref="Brep.CreateFaceOffsetField" path="/exception"/>
    public static SplineOffsetField CreateFaceOffsetField(BrepRecord body, BrepFaceId face,
        ReadOnlySpan<SurfaceControlPointOffset> moves, SurfaceOffsetLocks locks = default) =>
        BrepConverter.ToKernel(body).CreateFaceOffsetField(face, moves, locks);

    /// <summary>Applies a saved spline displacement to one face in a portable body.</summary>
    /// <param name="body">The portable target body.</param>
    /// <param name="face">The face to edit in the target snapshot.</param>
    /// <param name="field">The normalized displacements to replay.</param>
    /// <returns>The portable body retaining the topology IDs and radial edge uses.</returns>
    /// <inheritdoc cref="Brep.WithFaceOffsetField" path="/exception"/>
    public static BrepRecord ApplyFaceOffsetField(BrepRecord body, BrepFaceId face, SplineOffsetField field)
    {
        var source = BrepConverter.ToKernel(body);
        return WriteDisplacedFaces(source, source.WithFaceOffsetField(face, field));
    }
}
