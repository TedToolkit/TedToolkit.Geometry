namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Bounds the model-space distance from a point to a trimmed face from below.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="point">The finite model-space query point.</param>
    /// <param name="requestedLowerBound">The finite nonnegative distance to try to prove.</param>
    /// <returns>A nonnegative distance no greater than the closest distance to the modeled face.</returns>
    /// <remarks>Positive requests can refine the bound around trims. Rectangles touching a trim
    /// enclosure remain in the search. If a trim cannot be enclosed, the support rectangle supplies
    /// a conservative bound. For a procedural face the result also accounts for the certified form deviation.
    /// The subdivision limit can leave the bound below the requested value.</remarks>
    /// <exception cref="ArgumentException">A query coordinate is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or requested bound is invalid.</exception>
    /// <exception cref="ArithmeticException">The required control hulls exceed the available precision.</exception>
    public double GetFaceDistanceLowerBound(BrepFaceId face, Point3d point, double requestedLowerBound = 0)
    {
        var entity = RequireFaceForQuery(face);
        var surface = entity.Surface;
        var trims = CertifiedFaceTrims.TryCreate(this, entity);
        var domain = surface.ActiveSurfaceBounds;
        if (trims is not null && trims.OuterBounds.TryIntersect(domain, out var trimmed))
            domain = trimmed;
        var deviation = entity.ProceduralBlend?.FormDeviationBound ?? entity.ProceduralSweep?.FormDeviationBound;
        return deviation is { } maximum
            ? surface.GetDefinitionDistanceLowerBound(point, requestedLowerBound, domain, maximum, trims)
            : surface.GetDistanceLowerBound(point, requestedLowerBound, domain, trims);
    }
}
