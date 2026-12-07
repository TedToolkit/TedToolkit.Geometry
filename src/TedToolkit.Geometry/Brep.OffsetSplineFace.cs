// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regularity check and replacement of implicit offsets in SolidCore's offset/offset_executive.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep OffsetSplineFace(double distance, double tolerance, CancellationToken cancellationToken)
    {
        var face = _faces[0];
        var surface = face.Surface;
        var domain = new FaceUvRegion(this, face).Domain;
        var regularity = surface.CheckOffsetRegularity(distance, domain, cancellationToken);
        if (regularity.Status == SurfaceOffsetRegularity.Fold)
        {
            var witness = regularity.FoldParameters!.Value;
            throw new InvalidOperationException(FormattableString.Invariant(
                $"The spline face offset folds at ({witness.X}, {witness.Y}). The smallest observed curvature radius on that side is {regularity.EstimatedOffsetLimit}."));
        }
        if (regularity.Status != SurfaceOffsetRegularity.Regular)
            throw new InvalidOperationException("The spline face offset could not be certified regular.");
        var fitTolerance = Math.Min(tolerance, Math.Max(Tolerance, 1e-12)) / 4;
        if (fitTolerance == 0 || !surface.TryFitNormalOffsetOnDomain(distance, fitTolerance, domain, out var fitted,
                out var bound, cancellationToken))
            throw new NotSupportedException("The spline face offset did not reach the fitting tolerance.");

        return ReplaceRegularOffsetChart(fitted, new OffsetFaceDefinition(surface, distance, bound), TryReadOffsetSplineSides(face));
    }
}
