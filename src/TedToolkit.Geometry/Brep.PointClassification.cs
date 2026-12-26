// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts SmBrep::Point3DClassify in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The region or boundary element that contains a queried point.</summary>
public enum BrepPointLocation
{
    /// <summary>The available queries could not resolve a classification.</summary>
    Undetermined,
    /// <summary>The point lies in a region, including bounded voids and the exterior.</summary>
    Region,
    /// <summary>The point matches a trimmed face.</summary>
    Face,
    /// <summary>The point matches a topological edge.</summary>
    Edge,
    /// <summary>The point matches a topological vertex.</summary>
    Vertex,
}

/// <summary>The classification of a point against a B-rep snapshot.</summary>
public readonly record struct BrepPointClassification
{
    internal BrepPointClassification(BrepRegionId region) => Region = region;

    internal BrepPointClassification(BrepClosestPoint boundary) => Boundary = boundary;

    /// <summary>Gets the containing region or the kind of contacted topology.</summary>
    public BrepPointLocation Location => Boundary switch
    {
        { Vertex: not null } => BrepPointLocation.Vertex,
        { Edge: not null } => BrepPointLocation.Edge,
        { Face: not null } => BrepPointLocation.Face,
        _ => Region.HasValue ? BrepPointLocation.Region : BrepPointLocation.Undetermined,
    };

    /// <summary>Gets the containing region ID, if classified into a region.</summary>
    public BrepRegionId? Region { get; }

    /// <summary>Gets the boundary entity and the point on it, if the boundary was matched.</summary>
    public BrepClosestPoint? Boundary { get; }
}

public sealed partial class Brep
{
    private static readonly Vector3d[] ClassificationRayDirections =
        [new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1), new(0, 0, -1)];

    /// <summary>Classifies a point against this B-rep's boundary and regions.</summary>
    /// <param name="point">The finite position in model space.</param>
    /// <param name="includeBoundary">Whether to test vertices, then edges, then trimmed faces before finding a region.</param>
    /// <param name="tolerance">The nonnegative finite contact and trim tolerance in model units.</param>
    /// <param name="bodyTolerance">The nonnegative finite additional support surface tolerance in model units.</param>
    /// <returns>The matched boundary witness, the containing region, or <see cref="BrepPointLocation.Undetermined"/>.</returns>
    /// <remarks>Classification uses the first resolved region. It tries each axis forward and then in reverse.
    /// Axes tangent to a cylinder or running along its wall within ten times the point tolerance come last.
    /// Within each group the order is X, Y, Z. Skipping the boundary search can leave a boundary point unresolved.</remarks>
    /// <exception cref="ArgumentException">The query point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">Required geometry cannot be evaluated at the available precision.</exception>
    public BrepPointClassification ClassifyPoint(Point3d point, bool includeBoundary = true,
        double tolerance = RayDefaultTolerance, double bodyTolerance = RayDefaultTolerance)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite query point is required.", nameof(point));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(bodyTolerance >= 0 && double.IsFinite(tolerance + bodyTolerance)))
            throw new ArgumentOutOfRangeException(nameof(bodyTolerance));

        var preparation = PrepareRayQueries();
        if (includeBoundary && FindPointBoundary(point, tolerance, bodyTolerance, preparation) is { } boundary)
            return new(boundary);
        if (_regions.Length == 1)
            return new(new BrepRegionId(0));

        var geometry = PrepareRaySearch(tolerance, preparation);
        foreach (var direction in ReadClassificationRays(point, tolerance, preparation))
        {
            var ray = FireRay(new(point, direction), tolerance, null, geometry);
            if (ray.Region is { } region)
                return new(region);
        }
        return default;
    }

    // SolidCore query/brep.rs::body_cylinders and classify_rays. An axis and its reverse share a line.
    internal ReadOnlySpan<Vector3d> ReadClassificationRays(Point3d point, double tolerance, PreparedBrepRayQueries preparation)
    {
        var band = 10 * tolerance;
        Span<bool> grazing = stackalloc bool[3];
        grazing.Clear();
        var delayed = 0;
        for (var index = 0; index < _faces.Length; index++)
        {
            if (_faces[index].SurfaceLabel is not CylinderFaceLabel || preparation.ReadRayCylinder(new(index)) is not { } cylinder)
                continue;
            var axis = cylinder.Frame.ZAxis;
            var offset = point.OffsetFrom(cylinder.Frame.Origin);
            for (var pair = 0; pair < grazing.Length; pair++)
            {
                if (grazing[pair])
                    continue;
                var normal = ClassificationRayDirections[2 * pair].Cross(axis);
                var length = Math.Sqrt(normal.LengthSquared);
                var distance = length > 1e-9 ? Math.Abs(offset.Dot(normal) / length)
                    : Math.Sqrt(offset.Subtract(axis.Scale(offset.Dot(axis))).LengthSquared);
                if (Math.Abs(distance - cylinder.Radius) <= band)
                {
                    grazing[pair] = true;
                    delayed += 2;
                }
            }
        }

        if (delayed == 0 || delayed == ClassificationRayDirections.Length)
            return ClassificationRayDirections;
        var ordered = new Vector3d[ClassificationRayDirections.Length];
        var clean = 0;
        var late = ordered.Length - delayed;
        for (var pair = 0; pair < grazing.Length; pair++)
        {
            var slot = grazing[pair] ? late : clean;
            ordered[slot] = ClassificationRayDirections[2 * pair];
            ordered[slot + 1] = ClassificationRayDirections[2 * pair + 1];
            if (grazing[pair])
                late += 2;
            else
                clean += 2;
        }
        return ordered;
    }

    private BrepClosestPoint? FindPointBoundary(Point3d point, double tolerance, double bodyTolerance, PreparedBrepRayQueries preparation,
        bool useCachedIndex = false)
    {
        var contacts = new List<RayContact>();
        CollectPointVertexContacts(point, tolerance, contacts,
            useCachedIndex ? preparation.FindVertexCandidates(point, tolerance) : null);
        if (contacts.Count == 0)
            CollectPointEdgeContacts(point, tolerance, contacts,
                useCachedIndex ? preparation.FindEdgeCandidates(point, tolerance) : null);
        if (contacts.Count == 0)
            CollectPointFaceContacts(point, tolerance, bodyTolerance, contacts, preparation,
                useCachedIndex ? preparation.FindFaceCandidates(point, tolerance + bodyTolerance) : null);
        if (contacts.Count == 0)
            return null;

        var contact = contacts.MinBy(contact => contact.Hit.Distance);
        var hit = contact.Hit;
        return new(hit.Point, hit.Distance, vertex: hit.Vertex, edge: hit.Edge,
            edgeParameter: hit.Edge.HasValue ? contact.EdgeParameter : null, edgeSide: hit.Edge.HasValue ? contact.EdgeSide : null,
            face: hit.Face, surfaceParameters: hit.Face.HasValue ? contact.Parameters : null);
    }
}
