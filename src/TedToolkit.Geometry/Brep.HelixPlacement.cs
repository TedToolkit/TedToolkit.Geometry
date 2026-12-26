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
    /// <remarks>This overload requires the full parameter rectangle. For an edited wall, provide a pick
    /// to select the generator whose axial interval controls the winding.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face does not belong to the body.</exception>
    public HelixRefusal? PlaceHelix(BrepFaceId face, HelixRequest request, out HelixPlacement? placement)
        => PlaceHelixCore(face, null, request, out placement);

    /// <summary>Places a helix using the axial extent of a picked generator on a trimmed cylinder or cone.</summary>
    /// <param name="face">The selected wall face in this body.</param>
    /// <param name="pick">Model-space selection, projected onto the support to choose a generator.</param>
    /// <param name="request">Winding and station conditions, with angles in degrees.</param>
    /// <param name="placement">The solved winding, or null on refusal.</param>
    /// <returns>Null on success. An unsuitable pick or empty section gives <see cref="HelixRefusal.Surface"/>.</returns>
    /// <remarks>The first and last stations across all occupied pieces determine the available height.
    /// The selection determines the height independently of the winding's start and end bearings.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face does not belong to the body.</exception>
    public HelixRefusal? PlaceHelix(BrepFaceId face, Point3d pick, HelixRequest request, out HelixPlacement? placement)
        => PlaceHelixCore(face, pick, request, out placement);

    private HelixRefusal? PlaceHelixCore(BrepFaceId face, Point3d? pick, HelixRequest request, out HelixPlacement? placement)
    {
        placement = null;
        var entity = RequireFaceForQuery(face);
        if (entity.SurfaceLabel is ConeFaceLabel cone && Math.Abs(cone.HalfAngleRadians) < 1e-12 ||
            ReadAnalyticFootSupport(entity) is not { } support ||
            !HelixPlacement.ReadSupport(support.Surface, out var origin, out var axis, out _, out _) ||
            ReadAnalyticChart(entity.NurbsForm, support.Surface) is not { } chart)
            return HelixRefusal.Surface;

        var domain = new BrepFaceSurface3d(entity).Domain;
        var angle = chart.AngularV ? domain.Midpoint.Y : domain.Midpoint.X;
        var range = chart.AngularV ? domain.U : domain.V;
        if (pick is { } point)
        {
            if (!TryPickHelixGenerator(face, entity, point, support.Surface, support.Frame, domain, chart.AngularV,
                    out angle) || !TryClipHelixGenerator(entity, chart.AngularV, angle, range, out range))
                return HelixRefusal.Surface;
        }
        else if (!entity.Loops.IsEmpty && CertifiedFaceTrims.TryCreate(this, entity)?.CoversRectangle(domain) != true)
            return HelixRefusal.Surface;

        // Take stations along the axis pointing away from the tip, even on a narrowing cone.
        var first = Station(range.Min);
        var last = Station(range.Max);
        if (!(double.IsFinite(first) && double.IsFinite(last)))
            return HelixRefusal.Surface;
        return HelixPlacement.Place(support.Surface, new(first, last), request, out placement);

        double Station(double parameter) => (chart.AngularV
            ? entity.NurbsForm.Evaluate(parameter, angle)
            : entity.NurbsForm.Evaluate(angle, parameter)).OffsetFrom(origin).Dot(axis);
    }
}
