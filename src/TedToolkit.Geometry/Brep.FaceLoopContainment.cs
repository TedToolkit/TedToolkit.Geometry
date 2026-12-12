// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts area-loop orientation and containment in query/face/p4.rs and heal/face_props.rs.

namespace TedToolkit.Geometry;

/// <summary>The nesting role of a connected loop in its face chart.</summary>
public enum BrepFaceLoopRole
{
    /// <summary>An isolated vertex loop with no UV boundary.</summary>
    Point,
    /// <summary>An area loop enclosed by no other loop.</summary>
    Outer,
    /// <summary>An area loop directly enclosed by an outer loop.</summary>
    Inner,
    /// <summary>An area loop at a positive, even nesting depth.</summary>
    NestedEven,
    /// <summary>An area loop at an odd nesting depth greater than one.</summary>
    NestedOdd,
    /// <summary>A winding loop on the lower side of a periodic band.</summary>
    PeriodicLower,
    /// <summary>A winding loop on the upper side of a periodic band.</summary>
    PeriodicUpper,
}

/// <summary>The chart winding and containment of one face loop.</summary>
/// <param name="Loop">The loop in the queried snapshot.</param>
/// <param name="Role">The loop's containment class.</param>
/// <param name="Orientation">The observed winding, independent of the containment role. For a periodic boundary,
/// counterclockwise places the positive transverse side to the left of the traversal.</param>
/// <param name="Parent">The containing loop in the final bisector tree or the lower boundary of the containing band.</param>
public readonly record struct BrepFaceLoopClassification(
    BrepLoopId Loop, BrepFaceLoopRole Role, BrepLoopOrientation Orientation, BrepLoopId? Parent)
{
    /// <summary>The axis along which a periodic boundary winds.</summary>
    public SurfaceParameterAxis? WindingAxis { get; init; }

    /// <summary>The other boundary of the band, which can be a winding loop or a point loop at a pole.</summary>
    public BrepLoopId? PeriodicPartner { get; init; }
}

public sealed partial class Brep
{
    /// <summary>Classifies connected area loops and winding boundaries in the natural chart of a face.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="loops">The classifications in face-loop order on success, or an empty array on refusal.</param>
    /// <param name="cancellationToken">Cancels loop and trim-pair processing.</param>
    /// <returns>True when the containment forest can be determined from connected trim curves.</returns>
    /// <remarks>Multiple top-level contours and isolated vertices are allowed. For planar loops with a transverse bisector,
    /// roles use the first classified crossing and parent links use the final crossing tree.
    /// Geometry validation checks whether the actual loop boundaries touch or intersect.
    /// Winding boundaries can be ordered by seam contacts or by separate transverse ranges on a singly periodic chart.
    /// A doubly periodic chart starts at an entering seam contact and pairs loops in cyclic order.
    /// On an incompletely seamed chart, a cyclic bisector can require an entering winding contact.
    /// Unresolved crossings can prevent a classification.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The classification was canceled.</exception>
    public bool TryClassifyFaceLoops(BrepFaceId face, out BrepFaceLoopClassification[] loops,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        loops = [];
        var ids = entity.Loops;
        if (ids.IsEmpty)
            return false;

        if (entity.Plane is { } plane &&
            ClassifyPlanarLoopBisectors(entity, plane, out var planar, cancellationToken) is { } classified)
        {
            loops = planar;
            return classified;
        }

        var samples = new Point2d?[ids.Length];
        var bounds = new Bounds2d[ids.Length];
        var winding = new BrepLoopOrientation[ids.Length];
        var area = new List<int>(ids.Length);
        var periodic = new List<PeriodicLoopBoundary>();
        var classifications = new BrepFaceLoopClassification[ids.Length];
        var resolution = FaceUvRegion.ReadResolution(entity.Surface.ActiveSurfaceBounds);
        double transversePeriod;
        try
        {
            for (var i = 0; i < ids.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var loop = GetLoop(ids[i]);
                if (loop.Vertex.HasValue)
                    continue;
                for (var j = 0; j < loop.TrimCount; j++)
                    if (loop.GetTrim(j).ParameterCurve is null)
                        return false;
                winding[i] = ReadLoopOrientation(loop, resolution, cancellationToken, requireConnected: true, out bounds[i]);
                if (winding[i] == BrepLoopOrientation.Undetermined &&
                    ReadPeriodicLoopBoundary(entity, loop, i, resolution, cancellationToken) is { } boundary)
                {
                    periodic.Add(boundary);
                    continue;
                }
                samples[i] = ReadLoopNestingSample(entity, loop, cancellationToken);
                if (winding[i] == BrepLoopOrientation.Undetermined || samples[i] is null)
                    return false;
                area.Add(i);
            }

            if (area.Count + periodic.Count == 0 ||
                area.Count + periodic.Count > 1 && FindLoopIntersection(entity, cancellationToken, requireResolved: true) is not null ||
                !ClassifyPeriodicLoopBoundaries(entity, periodic, resolution, classifications, out transversePeriod))
                return false;
            if (transversePeriod > 0 && area is [var hole] &&
                !CheckCyclicBandBisector(entity, hole, periodic, resolution, cancellationToken))
                return false;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }

        var containers = new List<int>[ids.Length];
        foreach (var i in area)
        {
            var sample = samples[i]!.Value;
            var parents = new List<int>();
            foreach (var j in area)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (i == j)
                    continue;
                var location = ClassifyLoopNestingSample(entity, ids[j], sample);
                if (location is BrepLoopUvLocation.Boundary or BrepLoopUvLocation.Undetermined)
                    return false;
                if (location == BrepLoopUvLocation.Inside)
                    parents.Add(j);
            }
            containers[i] = parents;
        }

        for (var i = 0; i < ids.Length; i++)
        {
            if (classifications[i].WindingAxis.HasValue || classifications[i].PeriodicPartner.HasValue)
                continue;
            if (containers[i] is not { } parents)
            {
                classifications[i] = new(ids[i], BrepFaceLoopRole.Point, default, null);
                continue;
            }
            if (!TryFindPeriodicParent(bounds[i], periodic, resolution, transversePeriod, out var bandRoot))
                return false;
            var depth = parents.Count + (bandRoot.HasValue ? 1 : 0);
            BrepLoopId? parent = bandRoot is { } root ? ids[root] : null;
            if (parents.Count != 0)
            {
                var index = parents.MaxBy(candidate => containers[candidate].Count);
                // An immediate parent must have exactly the same ancestors except for itself.
                if (containers[index].Count != parents.Count - 1 ||
                    !containers[index].All(parents.Contains))
                    return false;
                parent = ids[index];
            }
            var role = depth switch
            {
                0 => BrepFaceLoopRole.Outer,
                1 => BrepFaceLoopRole.Inner,
                _ when depth % 2 == 0 => BrepFaceLoopRole.NestedEven,
                _ => BrepFaceLoopRole.NestedOdd,
            };
            classifications[i] = new(ids[i], role, winding[i], parent);
        }
        loops = classifications;
        return true;
    }
}
