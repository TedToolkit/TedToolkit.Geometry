// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the collapsed-side fan enclosure in query/seam_bound.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using SurfaceJet = TedToolkit.Geometry.SurfaceCertification.GapSurfaceJet;

namespace TedToolkit.Geometry;

public static partial class SeamContinuityQueries
{
    private sealed partial class SeamAngleProof
    {
        // Keep the interval evaluation of the fan partials tight across the collapsed side.
        private const int ApexParts = 64;

        private bool TryReadApexBand(Side side, SeamPiece piece, Interval u, Interval v, double gap, out NormalBand band)
        {
            band = default;
            if (side.ApexSides.Length == 0 ||
                !SurfaceCertification.TryReadGapCurveJetAcrossSpans(_curve, new(piece.Min, piece.Max), 0, out var seam))
                return false;
            foreach (var apex in side.ApexSides)
            {
                _cancellationToken.ThrowIfCancellationRequested();
                var distance = ((seam.Position - new RoundedVector3d(apex.Point)).ScaledLength() + gap).High;
                if (TryReadFan(side.Surface, apex, apex.AcrossU ? u : v, distance, out var cones))
                {
                    band = new(cones, null);
                    return true;
                }
            }
            return false;
        }

        private static CollapsedSide[] ReadCollapsedSides(BSplineSurface surface)
        {
            var sides = new List<CollapsedSide>();
            var u = surface.ControlPointCountU;
            var v = surface.ControlPointCountV;
            Read(true, false, 0, 1, v, surface.KnotsU[0] == surface.ActiveSurfaceBounds.U.Min);
            Read(true, true, (u - 1) * v, 1, v, surface.KnotsU[^1] == surface.ActiveSurfaceBounds.U.Max);
            Read(false, false, 0, v, u, surface.KnotsV[0] == surface.ActiveSurfaceBounds.V.Min);
            Read(false, true, v - 1, v, u, surface.KnotsV[^1] == surface.ActiveSurfaceBounds.V.Max);
            return sides.ToArray();

            void Read(bool acrossU, bool atEnd, int start, int stride, int count, bool clamped)
            {
                if (!clamped)
                    return;
                var net = surface.ControlPoints;
                var apex = net[start];
                for (var i = 1; i < count; i++)
                    if (net[start + i * stride] != apex)
                        return;
                sides.Add(new(acrossU, atEnd, apex));
            }
        }

        private static Point2d? ReadApexParameters(Bounds2d bounds, CollapsedSide[] sides, Point3d point, Point2d? hint)
        {
            foreach (var side in sides)
            {
                if (side.Point != point)
                    continue;
                var along = hint ?? new(bounds.U.Midpoint, bounds.V.Midpoint);
                return side.AcrossU
                    ? new(side.AtEnd ? bounds.U.Max : bounds.U.Min, along.Y)
                    : new(along.X, side.AtEnd ? bounds.V.Max : bounds.V.Min);
            }
            return null;
        }

        private static bool TryReadFan(BSplineSurface surface, CollapsedSide apex, Interval trace, double distance,
            out NormalCone[] cones)
        {
            cones = [];
            var (across, along) = apex.AcrossU ? (surface.ActiveSurfaceBounds.U, surface.ActiveSurfaceBounds.V) :
                (surface.ActiveSurfaceBounds.V, surface.ActiveSurfaceBounds.U);
            var edge = apex.AtEnd ? across.Max : across.Min;
            var offset = apex.AtEnd ? ((Interval)edge - trace.Low).High : ((Interval)trace.High - edge).High;
            var cuts = new SortedSet<double>();
            for (var i = 0; i <= ApexParts; i++)
                cuts.Add(along.Evaluate(i / (double)ApexParts));
            foreach (var piece in CutNormalBox(new(along.Min, along.Max),
                         apex.AcrossU ? surface.KnotsV : surface.KnotsU, apex.AcrossU ? surface.DegreeV : surface.DegreeU))
                cuts.Add(piece.High);
            var boundaries = cuts.ToArray();
            var depth = Math.Max(((Interval)2 * offset).High, across.Length * 1e-6);
            for (var i = 0; i < FootGrowths; i++)
            {
                var strip = Math.Min(depth, across.Length);
                if (!(strip >= offset && strip > 0 && double.IsFinite(distance)))
                    return false;

                // Each sector has a direction with positive speed away from the
                // apex. Its projection bounds how deep a nearest foot can lie.
                var needed = 0d;
                for (var j = 1; j < boundaries.Length; j++)
                {
                    var sector = new Interval(boundaries[j - 1], boundaries[j]);
                    if (!ReadPartials(sector, Strip(strip), out var partials))
                        return false;
                    var tangent = apex.AcrossU ? partials.U : partials.V;
                    var direction = ReadCenter(tangent);
                    var speed = direction.Dot(tangent).Low;
                    if (!(speed > 0))
                        return false;
                    needed = Math.Max(needed, ((Interval)distance * direction.ScaledLength() / speed).High);
                }
                if (needed < strip || (strip == across.Length && needed <= strip))
                {
                    var n = new NormalCone[boundaries.Length - 1];
                    for (var j = 0; j < n.Length; j++)
                    {
                        var sector = new Interval(boundaries[j], boundaries[j + 1]);
                        if (!ReadPartials(sector, Strip(needed), out var partials) ||
                            !TryReadDirectionCone(partials.UV.Cross(apex.AcrossU ? partials.U : partials.V), out n[j]))
                            return false;
                    }
                    cones = n;
                    return true;
                }
                depth = ((Interval)2 * needed).High;
            }
            return false;

            Interval Strip(double width) => apex.AtEnd
                ? new(Math.Max(across.Min, Math.BitDecrement(edge - width)), edge)
                : new(edge, Math.Min(across.Max, Math.BitIncrement(edge + width)));

            bool ReadPartials(Interval tangent, Interval acrossPart, out SurfaceJet result)
            {
                result = default;
                var any = false;
                foreach (var part in CutNormalBox(acrossPart, apex.AcrossU ? surface.KnotsU : surface.KnotsV,
                             apex.AcrossU ? surface.DegreeU : surface.DegreeV))
                {
                    if (!SurfaceCertification.TryReadGapSurfaceJet(surface, apex.AcrossU ? part : tangent,
                            apex.AcrossU ? tangent : part, 2, out var jet))
                        return false;
                    result = any ? result.Union(jet) : jet;
                    any = true;
                }
                return any;
            }
        }

        private static bool TryReadDirectionCone(RoundedVector3d directions, out NormalCone cone)
        {
            cone = default;
            var center = ReadCenter(directions);
            if (!TryReadUnit(center, out var normal, out _))
                return false;
            // The cross product omits uncertainty parallel to the center normal.
            var across = (directions - center).Cross(normal).ScaledLength().High;
            var floor = directions.Dot(normal).Low;
            if (!(floor > 0 && double.IsFinite(across)))
                return false;
            var tangent = ((Interval)across / floor).High;
            var angle = Math.BitIncrement(Math.Atan(tangent) * (1 + AsinRoundoff));
            cone = new(normal, angle);
            return true;
        }

        private static RoundedVector3d ReadCenter(RoundedVector3d value) => new(Center(value.X), Center(value.Y), Center(value.Z));
        private readonly record struct CollapsedSide(bool AcrossU, bool AtEnd, Point3d Point);
    }
}
