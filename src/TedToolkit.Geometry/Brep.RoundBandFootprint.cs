// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two half-rim sweeps in blend/fillet_executive/session/keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record RoundFootprintHalf(BSplineSurface Wall, BSplineCurve Spatial, BSplineCurve WallUv,
        BSplineCurve BandUv, double Bound);

    private static RoundFootprintHalf[]? GetRoundFootprintSections(BrepFace band, Frame3d foot, double radius,
        double tolerance, double bound, CancellationToken token)
    {
        if (!(bound > tolerance) || band.SurfaceLabel is not CylinderFaceLabel roll ||
            !TryPlateRoundFrame(band, tolerance, out var axis, out var length, out var reverseAxial))
            return null;
        var relative = axis.ToLocal(foot.Origin);
        var guard = 32 * bound;
        if (Math.Abs(foot.ZAxis.Dot(axis.ZAxis)) > 1e-12 || relative.Z - radius <= guard ||
            relative.Z + radius >= length - guard)
            return null;
        var radial = foot.ZAxis.Dot(axis.XAxis) > 1 - 1e-12 ? relative.Y :
            foot.ZAxis.Dot(axis.YAxis) > 1 - 1e-12 ? relative.X : double.NaN;
        if (!(radial > radius + guard && radial + radius < roll.Radius - guard))
            return null;
        var halves = new RoundFootprintHalf[2];
        for (var i = 0; i < halves.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var hit = SurfaceIntersections.IntersectCylinders(new(foot, radius),
                new(i * Math.PI, -roll.Radius, (i + 1) * Math.PI, 0), new(axis, roll.Radius),
                new(0, 0, Math.PI / 2, length), bound / 2);
            if (hit.Curves is not [var section] || section.IsTangent || !hit.Points.IsEmpty ||
                !hit.Overlaps.IsEmpty || !(section.LiftDeviationBound <= bound / 2))
                return null;
            var wall = hit.FirstSurface.Spline;
            var source = section.Curve;
            var t = new ParameterInterval(source.DomainStart, source.DomainEnd);
            var wallUv = section.FirstParameters;
            var map = new SurfaceCoverMap(hit.SecondSurface.Spline.ActiveSurfaceBounds, band.Surface.ActiveSurfaceBounds,
                SwapAxes: true, ReverseU: reverseAxial, ReverseV: true);
            var bandUv = RechartPlateRoundCurve(section.SecondParameters, map);
            if (!source.TryBoundLiftGap(bandUv, band.Surface, out var gap, t, resolution: bound / 8,
                    sufficientBound: bound, cancellationToken: token) || gap > bound)
                return null;
            if (wallUv.Evaluate(t.Min).X > wallUv.Evaluate(t.Max).X)
                (source, wallUv, bandUv) = (source.Reverse(), wallUv.Reverse(), bandUv.Reverse());
            var chart = wall.ActiveSurfaceBounds;
            if (Math.Abs(wallUv.Evaluate(t.Min).X - chart.U.Min) > 1e-12 ||
                Math.Abs(wallUv.Evaluate(t.Max).X - chart.U.Max) > 1e-12 ||
                wallUv.ControlPoints.ToArray().Any(p => p.Y >= -guard))
                return null;
            halves[i] = new(wall, source, wallUv, bandUv, bound);
        }
        return halves;
    }
}
