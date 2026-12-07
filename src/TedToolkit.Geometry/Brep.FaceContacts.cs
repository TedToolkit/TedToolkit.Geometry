// Adapts the support and trim queries in SolidCore eval/query.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A nearby face and the query point's projection onto its support.</summary>
/// <param name="Face">The face ID in the queried snapshot.</param>
/// <param name="Support">The support parameters, position, and distance from the query point.</param>
public readonly record struct BrepFaceContact(BrepFaceId Face, BrepFaceSurfacePoint Support);

public sealed partial class Brep
{
    /// <summary>Finds all faces whose support and trimmed region meet a point within a model-space tolerance.</summary>
    /// <param name="point">The finite query point in model coordinates.</param>
    /// <param name="tolerance">The finite nonnegative model-space acceptance distance.</param>
    /// <param name="cancellationToken">Cancels the search between faces.</param>
    /// <returns>Contacts sorted by distance to the support, in face order at equal distances.</returns>
    /// <remarks>The projection must lie inside the trim, or the original query point must lie within
    /// tolerance of a spatial boundary edge or vertex. A contact near an edge reports the support
    /// projection and its distance, which can differ from the closest point and distance to the trim.
    /// Equally close parameters on a wound support prefer the center of the face's modeled rectangle.</remarks>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required projection exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepFaceContact[] FindFacesAtPoint(Point3d point, double tolerance, CancellationToken cancellationToken = default)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();

        var contacts = new List<BrepFaceContact>();
        var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, tolerance, SingleResult: true);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (face.Loops.IsEmpty)
                continue;
            var preferred = face.ModeledDomain?.Midpoint;
            var projected = face.Plane is { } plane
                ? plane.TryDropPoint(point, out var drop, mode: SurfacePointDropMode.OnSurface, distanceTolerance: tolerance)
                : face.NurbsForm.TryDropPoint(point, out drop, distanceTolerance: tolerance, preferredParameters: preferred);
            if (!projected || drop.Distance > tolerance)
                continue;
            var region = new FaceUvRegion(this, face);
            if (preferred is null && drop.HasMultipleSolutions && !region.Domain.Contains(drop.Parameters) &&
                face.NurbsForm.TryDropPoint(point, out var shifted, distanceTolerance: tolerance, preferredParameters: region.Domain.Midpoint) &&
                shifted.Distance <= tolerance)
                drop = shifted;
            if (!region.IsInterior(drop.Parameters) && !IsNearBoundary(face))
                continue;
            contacts.Add(new(new(i), new(drop.Parameters, drop.Point, drop.Distance)));
        }
        return contacts.OrderBy(contact => contact.Support.Distance).ToArray();

        bool IsNearBoundary(BrepFace face)
        {
            var (vertices, edges) = GetFaceBoundary(face);
            foreach (var vertex in vertices)
                if (GetVertex(vertex).Point.OffsetFrom(point).Length <= tolerance)
                    return true;
            foreach (var edge in edges)
                if (BrepCurveGeometry.SolvePoint(GetEdge(edge), point, options).Length != 0)
                    return true;
            return false;
        }
    }
}
