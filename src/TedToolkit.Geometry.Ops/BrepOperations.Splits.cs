using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Splits selected faces of a portable B-rep with bounded surface tools.</summary>
    /// <param name="body">The input snapshot.</param>
    /// <param name="faces">Distinct face IDs in the record.</param>
    /// <param name="tools">The surface records and their parameter rectangles, in execution order.</param>
    /// <param name="cancellationToken">Cancels conversion and splitting.</param>
    /// <returns>The edited record with the additional face counts in input order, or <see langword="null"/> when no face was divided.</returns>
    /// <inheritdoc cref="Brep.SplitFaces" path="/exception"/>
    public static (BrepRecord Body, ImmutableArray<int> AdditionalFaces)? SplitFaces(BrepRecord body, ReadOnlySpan<BrepFaceId> faces,
        ReadOnlySpan<(SurfaceRecord Surface, Bounds2d Domain)> tools, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var converted = new (ISurface3d Surface, Bounds2d Domain)[tools.Length];
        for (var i = 0; i < tools.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            converted[i] = (SurfaceConverter.ToKernel(tools[i].Surface), tools[i].Domain);
        }
        var result = source.SplitFaces(faces, converted, cancellationToken);
        return result is { } changed ? (BrepConverter.ToRecordWithRadialUses(changed.Body), changed.AdditionalFaces) : null;
    }

    /// <summary>Splits a portable solid with a bounded planar tool.</summary>
    /// <param name="body">The closed manifold solid record.</param>
    /// <param name="plane">The plane record whose U cross V direction defines the positive side.</param>
    /// <param name="domain">The finite positive-area rectangle in the plane's coordinates.</param>
    /// <param name="cancellationToken">Cancels conversion and splitting.</param>
    /// <returns>The two records in negative and positive order, the input twice for a miss, or <see langword="null"/> for an incomplete cut.</returns>
    /// <inheritdoc cref="Brep.SplitBody" path="/exception"/>
    public static (BrepRecord Negative, BrepRecord Positive)? SplitBody(BrepRecord body, PlanarSurfaceRecord plane, Bounds2d domain,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        return WriteSplitParts(body, source, source.SplitBody((PlanarSurface3d)SurfaceConverter.ToKernel(plane), domain, cancellationToken));
    }

    /// <summary>Splits a portable solid using a trimmed planar sheet or a joined spline-extrusion sheet.</summary>
    /// <param name="body">The closed manifold solid record.</param>
    /// <param name="sheet">The separate sheet record whose trim boundary covers the cut.</param>
    /// <param name="face">The face in the sheet record defining the positive direction.</param>
    /// <param name="cancellationToken">Cancels conversion and splitting.</param>
    /// <returns>The two records in negative and positive order, the input twice for a miss, or <see langword="null"/> for an incomplete cut.</returns>
    /// <inheritdoc cref="Brep.SplitBodyBySheet" path="/remarks"/>
    /// <inheritdoc cref="Brep.SplitBodyBySheet" path="/exception"/>
    public static (BrepRecord Negative, BrepRecord Positive)? SplitBodyBySheet(BrepRecord body, BrepRecord sheet, BrepFaceId face,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var tool = ReferenceEquals(body, sheet) ? source : BrepConverter.ToKernel(sheet, validateTopology: true);
        return WriteSplitParts(body, source, source.SplitBodyBySheet(tool, face, cancellationToken));
    }

    private static (BrepRecord Negative, BrepRecord Positive)? WriteSplitParts(BrepRecord record, Brep source,
        (Brep Negative, Brep Positive)? result) => result is not { } parts ? null :
        (ReferenceEquals(parts.Negative, source) ? record : BrepConverter.ToRecordWithRadialUses(parts.Negative),
            ReferenceEquals(parts.Positive, source) ? record : BrepConverter.ToRecordWithRadialUses(parts.Positive));
}
