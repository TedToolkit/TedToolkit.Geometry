// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Publishes the earlier cylinder on the angular and axial chart retained by
// fillet_solver/p2.rs::cylinder_fillet_geom_parts_of and the native face orienter.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record NativeCuspLeadSewChart(BrepFace Face, Bounds2d Source, BSplineSurface Carrier)
    {
        internal BSplineCurve Map(BSplineCurve source) => new(source.Degree,
            source.ControlPoints.ToArray().Select(point => new Point3d(
                (Source.V.Max - point.Y) / Source.Height, .25 + .5 * ((point.X - Source.U.Min) / Source.Width), 0))
                .ToArray(), source.Knots, source.Weights);

        internal static NativeCuspLeadSewChart? FromLead(BrepFace face)
        {
            var surface = face.Surface;
            var shape = surface.ActiveSurfaceBounds;
            if (face.SurfaceLabel is not CylinderFaceLabel { RoundDefinition: null } ||
                surface is not { DegreeU: 1, ControlPointCountU: 2, DegreeV: 2 } ||
                !(shape.Width > 0 && shape.Height > 0))
                return null;

            // First the unit axial rail was extended by half of its source
            // span on each end. The held span is a quarter to three quarters.
            // The angular reverse after the axis exchange preserves the normal.
            var published = surface.SwapUV().ReverseU().Reparameterize(new(0, .25, 1, .75));
            var result = new BrepFace(published, [], face.FirstSideIsReversed, face.MassAttribute,
                surfaceLabel: face.SurfaceLabel).WithTolerance(face.Tolerance);
            return new(result, shape, published);
        }
    }
}
