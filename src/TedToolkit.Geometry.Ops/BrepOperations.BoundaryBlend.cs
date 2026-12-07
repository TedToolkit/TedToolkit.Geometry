using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Appends a G2 boundary blend to a portable B-rep.</summary>
    /// <param name="record">The body whose faces and edges supply the blend rails.</param>
    /// <param name="firstFace">The first support face ID.</param>
    /// <param name="firstEdge">The first boundary edge ID.</param>
    /// <param name="secondFace">The second support face ID.</param>
    /// <param name="secondEdge">The second boundary edge ID.</param>
    /// <param name="reverseEndTangent">Whether to reverse the transverse derivative at the second rail.</param>
    /// <param name="cancellationToken">Cancels sampling and assembly.</param>
    /// <returns>The portable result and its new face ID.</returns>
    /// <seealso cref="Brep.AddBoundaryBlend"/>
    public static (BrepRecord Body, BrepFaceId BlendFace) AddBoundaryBlend(BrepRecord record, BrepFaceId firstFace, BrepEdgeId firstEdge,
        BrepFaceId secondFace, BrepEdgeId secondEdge, bool reverseEndTangent = false, CancellationToken cancellationToken = default)
    {
        var (body, face) = BrepConverter.ToKernel(record).AddBoundaryBlend(firstFace, firstEdge, secondFace, secondEdge,
            reverseEndTangent, cancellationToken);
        return (BrepConverter.ToRecordWithRadialUses(body), face);
    }

    /// <summary>Appends a ruled or derivative-controlled boundary blend to a portable B-rep.</summary>
    /// <param name="record">The body supplying both boundaries.</param>
    /// <param name="firstFace">The first support face ID.</param>
    /// <param name="firstEdge">The first boundary edge ID.</param>
    /// <param name="secondFace">The second support face ID.</param>
    /// <param name="secondEdge">The second boundary edge ID.</param>
    /// <param name="options">The continuity, direction, cusps, and tangent scale.</param>
    /// <param name="cancellationToken">Cancels construction.</param>
    /// <returns>The portable result and its new face ID.</returns>
    public static (BrepRecord Body, BrepFaceId BlendFace) AddBoundaryBlend(BrepRecord record, BrepFaceId firstFace, BrepEdgeId firstEdge,
        BrepFaceId secondFace, BrepEdgeId secondEdge, BoundaryBlendOptions options, CancellationToken cancellationToken = default)
    {
        var (body, face) = BrepConverter.ToKernel(record).AddBoundaryBlend(firstFace, firstEdge, secondFace, secondEdge,
            options, cancellationToken);
        return (BrepConverter.ToRecordWithRadialUses(body), face);
    }

    /// <summary>Builds a portable spline transition between two face boundaries.</summary>
    /// <param name="first">The record supplying the first boundary.</param>
    /// <param name="firstFace">The first record's support face ID.</param>
    /// <param name="firstEdge">The first record's boundary edge ID.</param>
    /// <param name="second">The record supplying the second boundary.</param>
    /// <param name="secondFace">The second record's support face ID.</param>
    /// <param name="secondEdge">The second record's boundary edge ID.</param>
    /// <param name="options">The continuity, direction, cusps, and tangent scale. Null selects G2.</param>
    /// <param name="cancellationToken">Cancels construction.</param>
    /// <returns>The portable blend spline.</returns>
    /// <seealso cref="Brep.CreateBoundaryBlendSurface(BrepFaceId,BrepEdgeId,Brep,BrepFaceId,BrepEdgeId,BoundaryBlendOptions,CancellationToken)"/>
    public static SplineSurfaceRecord CreateBoundaryBlendSurface(BrepRecord first, BrepFaceId firstFace, BrepEdgeId firstEdge,
        BrepRecord second, BrepFaceId secondFace, BrepEdgeId secondEdge, BoundaryBlendOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        var source = BrepConverter.ToKernel(first);
        var opposite = ReferenceEquals(first, second) ? source : BrepConverter.ToKernel(second);
        var surface = source.CreateBoundaryBlendSurface(firstFace, firstEdge, opposite, secondFace, secondEdge, options, cancellationToken);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(surface);
    }

    /// <summary>Builds a portable spline transition between explicit face-edge occurrences.</summary>
    /// <param name="first">The record supplying the first boundary.</param>
    /// <param name="firstUse">The first face, loop, and trim occurrence.</param>
    /// <param name="second">The record supplying the second boundary.</param>
    /// <param name="secondUse">The second face, loop, and trim occurrence.</param>
    /// <param name="options">The blend options. Null selects G2.</param>
    /// <param name="cancellationToken">Cancels sampling and construction.</param>
    /// <returns>The portable blend spline.</returns>
    /// <seealso cref="Brep.CreateBoundaryBlendSurface(BrepEdgeUseReference,Brep,BrepEdgeUseReference,BoundaryBlendOptions,CancellationToken)"/>
    public static SplineSurfaceRecord CreateBoundaryBlendSurface(BrepRecord first, BrepEdgeUseReference firstUse,
        BrepRecord second, BrepEdgeUseReference secondUse, BoundaryBlendOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        var source = BrepConverter.ToKernel(first);
        var opposite = ReferenceEquals(first, second) ? source : BrepConverter.ToKernel(second);
        var surface = source.CreateBoundaryBlendSurface(firstUse, opposite, secondUse, options, cancellationToken);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(surface);
    }
}
