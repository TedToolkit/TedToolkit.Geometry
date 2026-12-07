using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Builds the selected cavity of a portable merged inward offset as a manifold solid.</summary>
    /// <param name="source">The original body supplying the boundary for each probe.</param>
    /// <inheritdoc cref="Brep.BuildInsetCavity" path="/param[@name='inset' or @name='wall' or @name='cancellationToken']" />
    /// <returns>The portable cavity body.</returns>
    /// <seealso cref="Brep.BuildInsetCavity" />
    public static BrepRecord BuildInsetCavity(BrepRecord source, BrepRecord inset, double wall, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(source)
            .BuildInsetCavity(BrepConverter.ToKernel(inset), wall, cancellationToken));

    /// <summary>Selects the finite regions to retain when closing a portable inward solid offset.</summary>
    /// <param name="source">The original body supplying the boundary for each probe.</param>
    /// <inheritdoc cref="Brep.GetInsetRegionsToKeep" path="/param[@name='inset' or @name='wall' or @name='cancellationToken']" />
    /// <inheritdoc cref="Brep.GetInsetRegionsToKeep" path="/returns" />
    /// <seealso cref="Brep.GetInsetRegionsToKeep" />
    public static BrepRegionId[] GetInsetRegionsToKeep(BrepRecord source, BrepRecord inset, double wall,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(source).GetInsetRegionsToKeep(BrepConverter.ToKernel(inset), wall, cancellationToken);

    /// <summary>Checks the directional boundary witnesses of a finite region in a portable inset.</summary>
    /// <param name="source">The original body supplying the boundary for each probe.</param>
    /// <param name="inset">The merged inset snapshot.</param>
    /// <param name="region">The finite region in the inset snapshot.</param>
    /// <param name="wall">The finite positive wall distance.</param>
    /// <param name="cancellationToken">Cancels between the individual face probes.</param>
    /// <returns>The counts of source boundary witnesses for the candidate region.</returns>
    /// <seealso cref="Brep.CheckInsetCavity"/>
    public static BrepInsetCavity CheckInsetCavity(BrepRecord source, BrepRecord inset, BrepRegionId region, double wall,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(source).CheckInsetCavity(BrepConverter.ToKernel(inset), region, wall, cancellationToken);

    /// <summary>Reads the two sides of a potential offset lens in a portable solid.</summary>
    /// <param name="source">The original solid.</param>
    /// <param name="face">The face in the source record.</param>
    /// <param name="cancellationToken">Cancels the vertex incidence search.</param>
    /// <returns>The lens topology, or null when the face does not qualify.</returns>
    /// <seealso cref="Brep.GetOffsetLens"/>
    public static BrepOffsetLens? GetOffsetLens(BrepRecord source, BrepFaceId face, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(source, validateTopology: true).GetOffsetLens(face, cancellationToken);

    /// <summary>Bounds the crossing of an inset wall with a tangent spherical opening in a portable solid.</summary>
    /// <param name="source">The original solid.</param>
    /// <inheritdoc cref="Brep.GetSphericalOpeningWallCrossing" path="/param[@name='opening' or @name='edge' or @name='wall' or @name='cancellationToken']"/>
    /// <inheritdoc cref="Brep.GetSphericalOpeningWallCrossing" path="/returns"/>
    public static double? GetSphericalOpeningWallCrossing(BrepRecord source, BrepFaceId opening, BrepEdgeId edge, double wall,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(source, validateTopology: true).GetSphericalOpeningWallCrossing(opening, edge, wall, cancellationToken);

    /// <summary>Bounds the crossing of an inset planar wall with a tangent cylindrical opening in a portable solid.</summary>
    /// <param name="source">The original solid.</param>
    /// <inheritdoc cref="Brep.GetCylindricalOpeningWallCrossing" path="/param[@name='opening' or @name='edge' or @name='wall' or @name='cancellationToken']"/>
    /// <inheritdoc cref="Brep.GetCylindricalOpeningWallCrossing" path="/returns"/>
    public static double? GetCylindricalOpeningWallCrossing(BrepRecord source, BrepFaceId opening, BrepEdgeId edge, double wall,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(source, validateTopology: true).GetCylindricalOpeningWallCrossing(opening, edge, wall, cancellationToken);

    /// <summary>Removes one reversed overlap from a portable planar sheet boundary.</summary>
    /// <param name="source">The original planar sheet.</param>
    /// <param name="result">The reconstructed sheet, or the source when no repair is made.</param>
    /// <param name="cancellationToken">Cancels overlap detection and boundary reconstruction.</param>
    /// <returns>True when the sheet was repaired.</returns>
    /// <seealso cref="Brep.TryRemovePlanarBoundarySpur"/>
    public static bool TryRemovePlanarBoundarySpur(BrepRecord source, out BrepRecord result,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (BrepConverter.ToKernel(source, validateTopology: true).TryRemovePlanarBoundarySpur(out var repaired, cancellationToken))
        {
            result = BrepConverter.ToRecordWithRadialUses(repaired);
            return true;
        }
        result = source;
        return false;
    }

    /// <summary>Moves a ring-torus band's sweep seam to a new meridian in a portable solid.</summary>
    /// <param name="source">The original solid.</param>
    /// <param name="face">The toroidal band face in the original solid.</param>
    /// <param name="radialDirection">A finite direction with a nonzero component perpendicular to the torus axis.</param>
    /// <param name="result">The reparameterized solid, or the source when the seam cannot be moved.</param>
    /// <param name="cancellationToken">Cancels angular lookup and the boundary rebuild.</param>
    /// <returns>True when the seam moved while preserving the covered geometry.</returns>
    /// <seealso cref="Brep.TryMoveToroidalBandSeam"/>
    public static bool TryMoveToroidalBandSeam(BrepRecord source, BrepFaceId face, Vector3d radialDirection, out BrepRecord result,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (BrepConverter.ToKernel(source, validateTopology: true).TryMoveToroidalBandSeam(face, radialDirection, out var moved,
                cancellationToken))
        {
            result = BrepConverter.ToRecordWithRadialUses(moved);
            return true;
        }
        result = source;
        return false;
    }
}
