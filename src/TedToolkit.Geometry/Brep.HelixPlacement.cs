// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric part of doc/src/project.rs::helix_on_face.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Places a helix on the cylindrical or conical support of a rectangular wall face.</summary>
    /// <param name="face">The selected wall face in this body.</param>
    /// <param name="request">Winding and station conditions, with angles in degrees.</param>
    /// <param name="placement">The solved winding, or null on refusal.</param>
    /// <returns>Null on success, otherwise the geometric reason for refusal.</returns>
    /// <remarks>The winding uses the support beyond the selected generator. Only verified analytic
    /// charts whose entire parameter rectangle is occupied have a generator extent independent of
    /// the picked angle. A negative cone slope reverses the axis to point away from the tip.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face does not belong to the body.</exception>
    public HelixRefusal? PlaceHelix(BrepFaceId face, HelixRequest request, out HelixPlacement? placement)
    {
        placement = null;
        var entity = RequireFaceForQuery(face);
        if (entity.SurfaceLabel is ConeFaceLabel cone && Math.Abs(cone.HalfAngleRadians) < 1e-12 ||
            ReadAnalyticFootSupport(entity) is not { } support ||
            !HelixPlacement.ReadSupport(support.Surface, out var origin, out var axis, out _, out _) ||
            ReadAnalyticChart(entity.NurbsForm, support.Surface) is not { } chart)
            return HelixRefusal.Surface;

        var surface = new BrepFaceSurface3d(entity);
        var domain = surface.Domain;
        if (!entity.Loops.IsEmpty && CertifiedFaceTrims.TryCreate(this, entity)?.CoversRectangle(domain) != true)
            return HelixRefusal.Surface;

        // For this chart a generator spans the same axial interval at every angle.
        // Project both ends, not the corners of a world-aligned face box.
        var near = chart.AngularV ? new Point2d(domain.Min.X, domain.Midpoint.Y) : new(domain.Midpoint.X, domain.Min.Y);
        var far = chart.AngularV ? new Point2d(domain.Max.X, domain.Midpoint.Y) : new(domain.Midpoint.X, domain.Max.Y);
        var first = entity.NurbsForm.Evaluate(near.X, near.Y).OffsetFrom(origin).Dot(axis);
        var last = entity.NurbsForm.Evaluate(far.X, far.Y).OffsetFrom(origin).Dot(axis);
        if (!(double.IsFinite(first) && double.IsFinite(last)))
            return HelixRefusal.Surface;
        return HelixPlacement.Place(support.Surface, new(first, last), request, out placement);
    }
}
