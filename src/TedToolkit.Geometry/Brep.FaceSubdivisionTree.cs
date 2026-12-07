namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Builds a spatial subdivision of a spline face and classifies its UV patches against the trims.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="options">The geometric subdivision controls.</param>
    /// <param name="domain">An active UV rectangle, or null for the whole support domain.</param>
    /// <param name="cancellationToken">Cancels subdivision or classification.</param>
    /// <returns>The support's tree with face classification recorded on each node.</returns>
    /// <remarks>A patch whose UV box may meet a trim remains a boundary candidate. Patches clear of
    /// all trim bounds are classified by interior membership.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, domain, or a subdivision control is invalid.</exception>
    /// <exception cref="ArithmeticException">A required patch or trim cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public SpatialTree<SurfaceSubdivisionData> CreateFaceSubdivisionTree(BrepFaceId face,
        SurfaceSubdivisionOptions options = default, Bounds2d? domain = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return PrepareFaceQueries(face).CreateSubdivisionTree(options, domain, cancellationToken);
    }
}
