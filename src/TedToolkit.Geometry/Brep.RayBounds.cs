// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/api_queries.rs::brep_ray_box and query/face/p1.rs::linear_face_surface_box.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Returns a conservative body enclosure for culling rays without solving extrema.</summary>
    /// <param name="cancellationToken">Cancels the enclosure query between face reads.</param>
    /// <returns>The loose body bounds widened by surface control-net bounds where needed, or initial bounds for an empty body.</returns>
    /// <remarks>On a face linear in one parametric direction the normal loose box can contain only the
    /// edges and vertices. An interior knot can carry a bulge outside that box. This query therefore also
    /// includes the modeled surface's control net, padded by its tolerance. Retained procedural definitions
    /// additionally include their certified form deviation.</remarks>
    /// <exception cref="InvalidOperationException">The body has no finite ordered ray enclosure.</exception>
    /// <exception cref="ArithmeticException">An enclosure exceeds the available finite coordinate range.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public Bounds3d GetRayBounds(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var bounds = GetBounds(BrepBoundsMode.Loose, Tolerance);
        foreach (var vertex in _vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (vertex.Tolerance > Tolerance)
                bounds = bounds.Union(PadBounds(new Bounds3d(vertex.Point), vertex.Tolerance));
        }
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (_edges[i].Tolerance > Tolerance)
                bounds = bounds.Union(PadBounds(GetEdgeBounds(new(i)), _edges[i].Tolerance));
        }
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var surface = face.Surface;
            var deviation = face.ProceduralBlend?.FormDeviationBound ?? face.ProceduralSweep?.FormDeviationBound ??
                face.OffsetDefinition?.FormDeviationBound ?? 0;
            if (surface.DegreeU != 1 && surface.DegreeV != 1 && deviation == 0)
            {
                if (face.Tolerance > Tolerance)
                    bounds = bounds.Union(GetFaceBounds(face, tight: false, face.Tolerance));
                continue;
            }
            // A zero authored face tolerance uses the body's tolerance in the portable record contract.
            var tolerance = face.Tolerance > 0 ? face.Tolerance : Tolerance;
            var padding = deviation == 0 ? tolerance : ((RoundedInterval)tolerance + deviation).High;
            if (!double.IsFinite(padding))
                throw new ArithmeticException("The ray enclosure padding exceeds the finite coordinate range.");
            bounds = bounds.Union(surface.GetControlNetBounds(padding));
        }
        if (!bounds.IsInitial && (!bounds.IsValid || !bounds.Min.IsFinite || !bounds.Max.IsFinite))
            throw new InvalidOperationException("The body has no finite ordered ray enclosure.");
        return bounds;
    }
}
