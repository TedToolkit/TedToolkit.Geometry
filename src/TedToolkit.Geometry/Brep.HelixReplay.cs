// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts doc/src/project.rs::helix_on_face and kernel-solidcore/src/body.rs::{nearest_face, size}.

namespace TedToolkit.Geometry;

/// <summary>A resolved helical winding and its model-space witness for the next edit.</summary>
/// <param name="BodyName">Name of the selected solid or sheet.</param>
/// <param name="Face">Face in the current body, valid only for that snapshot.</param>
/// <param name="Pick">Pick moved onto the untrimmed support. Save this point with the name and original request.</param>
/// <param name="BodySize">Characteristic size from the body's vertices in model units.</param>
/// <param name="Placement">The placed helix on the current surface.</param>
public sealed record HelixBinding(string BodyName, BrepFaceId Face, Point3d Pick, double BodySize, HelixPlacement Placement);

public sealed partial class Brep
{
    /// <summary>Resolves a saved helix pick against the current named bodies, in model order.</summary>
    /// <param name="bodies">Exact solids and sheets with their model names.</param>
    /// <param name="bodyName">An empty string searches all bodies. A saved name restricts the search to that body.</param>
    /// <param name="pick">Current model-space witness from the preceding successful resolution or the first selection.</param>
    /// <param name="request">The original winding conditions, independent of the face selection.</param>
    /// <param name="binding">The updated pick and winding, or null on refusal.</param>
    /// <returns>Null on success. A missing, distant or unsuitable nearest face gives <see cref="HelixRefusal.Surface"/>.</returns>
    /// <remarks>Distance is measured to trimmed faces. Exact ties retain the first body and face.
    /// The nearest face must qualify even when a different body has a suitable round support.</remarks>
    public static HelixRefusal? ReplayHelix(ReadOnlySpan<(string Name, Brep Body)> bodies, string bodyName,
        Point3d pick, HelixRequest request, out HelixBinding? binding)
    {
        ArgumentNullException.ThrowIfNull(bodyName);
        binding = null;
        if (!pick.IsFinite)
            return HelixRefusal.Surface;

        Brep? selected = null;
        var selectedName = string.Empty;
        var face = default(BrepFaceId);
        var closest = double.PositiveInfinity;
        var size = 0d;
        foreach (var (name, body) in bodies)
        {
            if (bodyName.Length != 0 && name != bodyName)
                continue;
            var bounds = Bounds3d.Empty;
            foreach (var vertex in body.Vertices)
                bounds = bounds.Include(vertex.Point);
            var diagonal = bounds.Size.Length;
            if (!(diagonal > 0 && double.IsFinite(diagonal)))
                diagonal = 1;

            // Compare every trimmed face before checking the winner's type and distance.
            var faces = new BrepFaceId[body.Faces.Length];
            for (var i = 0; i < faces.Length; i++)
                faces[i] = new(i);
            if (!body.TryGetFacePointDistances(faces, [pick], Math.Max(diagonal, 1) * 100, out var distances, out _))
                continue;
            for (var i = 0; i < faces.Length; i++)
            {
                if (distances[i][0] is not { } distance || !(distance < closest))
                    continue;
                closest = distance;
                selected = body;
                selectedName = name;
                face = faces[i];
                size = Math.Max(diagonal, 1e-9);
            }
        }

        if (selected is null || closest > size * .25)
            return HelixRefusal.Surface;
        var entity = selected.GetFace(face);
        if (entity.SurfaceLabel is ConeFaceLabel cone && Math.Abs(cone.HalfAngleRadians) < 1e-12 ||
            ReadAnalyticFootSupport(entity) is not { } support ||
            !HelixPlacement.ReadSupport(support.Surface, out var origin, out _, out _, out var slope))
            return HelixRefusal.Surface;

        // kernel-api/src/face_surface.rs::nearest updates the bearing on the full
        // support. A cone projects onto a ray, so a pick behind its tip uses
        // the apex. An axial pick has no preferred radial direction.
        var local = support.Frame.ToLocal(pick);
        var updated = pick;
        if (local.X != 0 || local.Y != 0)
            updated = ReadAnalyticFoot(support.Surface, support.Frame, pick, 0)?.Position ?? (slope > 0 ? origin : pick);

        var refusal = selected.PlaceHelix(face, updated, request, out var placement);
        if (placement is null)
            return refusal;
        binding = new(selectedName, face, updated, size, placement);
        return null;
    }
}
