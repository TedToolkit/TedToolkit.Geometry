using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Drafts the selected faces of a portable solid and closes the shared boundary.</summary>
    /// <param name="body">The source solid record.</param>
    /// <param name="faces">Distinct face IDs in the source record.</param>
    /// <param name="draft">The neutral plane, unit pull direction, and signed angle.</param>
    /// <param name="tolerance">The optional positive modeling tolerance.</param>
    /// <param name="cancellationToken">Cancels preparation or construction.</param>
    /// <returns>The drafted solid in record form.</returns>
    /// <seealso cref="Brep.DraftFaces"/>
    public static BrepRecord DraftFaces(BrepRecord body, ReadOnlySpan<BrepFaceId> faces, SurfaceDraftRecord draft,
        double? tolerance = null, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(body)
            .DraftFaces(faces, SurfaceConverter.ToKernel(draft), tolerance, cancellationToken));

    /// <summary>Computes a portable drafted support for one face of a recorded body.</summary>
    /// <param name="body">The source body in record form.</param>
    /// <param name="face">The face to draft, in the source body's face order.</param>
    /// <param name="draft">The neutral plane, unit pull direction, and signed angle.</param>
    /// <param name="result">The drafted support with its original chart and derivation on success.</param>
    /// <param name="refusal">The reason for a geometric refusal, or none on success.</param>
    /// <returns>True when the replacement support can be drafted.</returns>
    /// <seealso cref="Brep.TryDraftSurface"/>
    public static bool TryDraftSurface(BrepRecord body, BrepFaceId face, SurfaceDraftRecord draft,
        [NotNullWhen(true)] out DraftedFaceSurfaceRecord? result, out DraftSurfaceRefusal refusal)
    {
        result = null;
        if (!BrepConverter.ToKernel(body).TryDraftSurface(face, SurfaceConverter.ToKernel(draft), out var surface, out refusal))
            return false;
        result = (DraftedFaceSurfaceRecord)SurfaceConverter.ToRecord(surface);
        return true;
    }
}
