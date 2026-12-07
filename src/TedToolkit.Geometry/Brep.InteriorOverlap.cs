// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/contact.rs::interiors_disjoint in SolidCore.

namespace TedToolkit.Geometry;

/// <summary>The proved interior relationship between two B-rep solids.</summary>
public enum BrepInteriorOverlap
{
    /// <summary>The geometry or available proof could not decide the relationship.</summary>
    Undetermined,
    /// <summary>The interiors are disjoint. Boundary contact is allowed.</summary>
    Disjoint,
    /// <summary>The interiors share material.</summary>
    Overlaps,
}

public sealed partial class Brep
{
    /// <summary>Determines whether two closed manifold solids share interior volume.</summary>
    /// <param name="other">The second solid.</param>
    /// <param name="cancellationToken">Cancels the separation and intersection proofs.</param>
    /// <returns>The proved relationship, or <see cref="BrepInteriorOverlap.Undetermined"/>.</returns>
    /// <remarks>Boundary-only contact qualifies as disjoint. The query uses separation and local intersection proofs
    /// over the original snapshots. A sheet, a nonmanifold body, or an incomplete proof yields an undetermined result.</remarks>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public BrepInteriorOverlap ClassifyInteriorOverlap(Brep other, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || !other.IsManifoldSolid)
            return BrepInteriorOverlap.Undetermined;

        try
        {
            var a = new InteriorOperand(this, cancellationToken);
            var b = new InteriorOperand(other, cancellationToken);
            var scale = Math.Max(1, a.Bounds.Union(b.Bounds).Size.Length);
            if (!(a.Bounds.IsValid && b.Bounds.IsValid && double.IsFinite(scale)))
                return BrepInteriorOverlap.Undetermined;
            var margin = Tolerance + other.Tolerance + CertifiedGeometry.Gamma(16) * scale;
            if (a.Bounds.X.MinimumDistanceTo(b.Bounds.X) > margin || a.Bounds.Y.MinimumDistanceTo(b.Bounds.Y) > margin ||
                a.Bounds.Z.MinimumDistanceTo(b.Bounds.Z) > margin || HasSeparatingSupport(a, b, scale, cancellationToken))
                return BrepInteriorOverlap.Disjoint;

            // Try the local arrangement before spending the subdivision budget on almost touching bodies.
            var planar = ProvePlanarInteriorOverlap(a, b, scale, cancellationToken);
            if (planar != BrepInteriorOverlap.Undetermined)
                return planar;
            cancellationToken.ThrowIfCancellationRequested();
            var contact = ClassifyContact(other, 1e-9);
            cancellationToken.ThrowIfCancellationRequested();
            return contact.Kind == BrepContactKind.Separated ? BrepInteriorOverlap.Disjoint : BrepInteriorOverlap.Undetermined;
        }
        catch (ArithmeticException)
        {
            return BrepInteriorOverlap.Undetermined;
        }
    }

    private sealed class InteriorOperand
    {
        internal InteriorOperand(Brep body, CancellationToken cancellationToken)
        {
            Body = body;
            Bounds = Bounds3d.Empty;
            Faces = new InteriorFace[body._faces.Length];
            var exterior = LazyInitializer.EnsureInitialized(ref body._outwardFaceSides, body.ReadOutwardSides);
            for (var i = 0; i < Faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                var face = body.GetFace(id);
                var support = ReadInteriorPlane(face);
                var bounds = support is { } plane ? body.GetFaceBounds(id, modelTolerance: plane.Chart?.Resolution ?? 0) :
                    face.Surface.GetControlNetBounds();
                var edges = body.GetFaceBoundary(face).Edges;
                Faces[i] = new(id, face, support, bounds, exterior[i], edges);
                Bounds = Bounds.Union(bounds.Expand(face.Tolerance));
            }
        }

        internal Brep Body { get; }
        internal Bounds3d Bounds { get; }
        internal InteriorFace[] Faces { get; }

        private static InteriorPlane? ReadInteriorPlane(BrepFace face)
        {
            if (face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null)
                return null;
            if (face.Plane is { } affine && affine.AxisU.Cross(affine.AxisV).TryNormalizeDirection(out var normal))
                return new(new(affine.Origin, normal), affine, null);
            if (face.SurfaceLabel is null && AffineSurfaceChart.TryCreate(face.Surface, out var chart))
                return new(new(chart.Frame.Origin, chart.Frame.ZAxis), null, chart);
            return null;
        }
    }

    private readonly record struct InteriorPlane(Plane3d Plane, PlanarSurface3d? Affine, AffineSurfaceChart? Chart)
    {
        internal Point2d ParametersAt(Point3d point)
        {
            if (Chart is { } chart)
                return chart.ParametersOf(point);
            return Affine!.TryDropPoint(point, out var drop) ? drop.Parameters :
                throw new ArithmeticException("The planar face chart cannot project the axis point.");
        }
    }

    private sealed record InteriorFace(BrepFaceId Id, BrepFace Entity, InteriorPlane? Support, Bounds3d Bounds,
        bool? OutwardIsReversed, BrepEdgeId[] Edges)
    {
        internal (Frame3d Frame, double Radius)? Cylinder { get; } = ReadCylinder(Entity);

        private static (Frame3d Frame, double Radius)? ReadCylinder(BrepFace face)
        {
            (Frame3d Frame, double Radius) value = face.SurfaceLabel switch
            {
                CylinderFaceLabel cylinder => (cylinder.Frame, cylinder.Radius),
                ConeFaceLabel { HalfAngleRadians: 0 } cone => (cone.Frame, cone.RadiusAtOrigin),
                _ => default,
            };
            return value.Radius > 0 && double.IsFinite(value.Radius) && face.ProceduralBlend is null &&
                face.ProceduralSweep is null && face.DraftedSurface is null &&
                face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(value.Frame, value.Radius)) ? value : null;
        }
    }
}
