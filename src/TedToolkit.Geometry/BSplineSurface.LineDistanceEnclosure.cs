// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the distance and line-parameter exclusion in solidcore/src/surface/surface/certified_line.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Encloses the distances and foot parameters on a line for all points of a spline rectangle.</summary>
    /// <param name="line">The line with a finite origin and a finite nonzero direction.</param>
    /// <param name="surfaceRange">The finite positive UV rectangle inside the active domain.</param>
    /// <param name="distances">The perpendicular distance range in model units.</param>
    /// <param name="lineParameters">The feet's range in the line's original parameter units.</param>
    /// <returns>True if both outward-rounded enclosures are finite.</returns>
    public bool TryEncloseLineDistances(Line3d line, Bounds2d surfaceRange, out ParameterInterval distances,
        out ParameterInterval lineParameters)
    {
        distances = lineParameters = default;
        var (min, max) = (surfaceRange.Min, surfaceRange.Max);
        var (u, v) = (DomainU, DomainV);
        if (!line.Origin.IsFinite || !line.Direction.IsFinite || line.Direction == default ||
            !(u.Start <= min.X && min.X < max.X && max.X <= u.End && v.Start <= min.Y && min.Y < max.Y && max.Y <= v.End &&
              double.IsFinite(surfaceRange.Width) && double.IsFinite(surfaceRange.Height)) ||
            !SurfaceCertification.TryReadGapSurfaceJet(this, new(min.X, max.X), new(min.Y, max.Y), 0, out var jet,
                useDifferenceNets: true))
            return false;
        return TryEncloseLineDistances(jet.Position - new RoundedVector3d(line.Origin), line.Direction, out distances, out lineParameters);
    }

    private static bool TryEncloseLineDistances(RoundedVector3d displacement, Vector3d lineDirection, out ParameterInterval distances,
        out ParameterInterval lineParameters)
    {
        distances = lineParameters = default;
        var scale = lineDirection.MaximumMagnitude;
        var direction = new RoundedVector3d(((RoundedInterval)lineDirection.X).TightDivide(scale),
            ((RoundedInterval)lineDirection.Y).TightDivide(scale), ((RoundedInterval)lineDirection.Z).TightDivide(scale));
        var length = direction.ScaledLength();
        var gap = displacement.Cross(direction).ScaledLength().TightDivide(length);
        var stations = displacement.Dot(direction).TightDivide(direction.LengthSquared()).TightDivide(scale);
        if (!gap.IsFinite || !stations.IsFinite)
            return false;
        distances = new(Math.Max(0, gap.Low), gap.High);
        lineParameters = new(stations.Low, stations.High);
        return true;
    }
}
