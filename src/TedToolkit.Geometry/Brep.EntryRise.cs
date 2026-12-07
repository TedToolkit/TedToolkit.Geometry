// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ray, subdivision, and re-entry queries in solidcore/src/geom/entry_rise.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Measures positive ray hits of a trimmed face over the hole's circular reach.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="foot">The origin of the ray samples in the hole plane.</param>
    /// <param name="normal">The unit direction of the rays.</param>
    /// <param name="reach">The radial extent of the samples.</param>
    /// <param name="cancellationToken">Cancels ray sampling.</param>
    /// <returns>The greatest feasible sampled height along the axis.</returns>
    public double GetRayScannedEntryRise(BrepFaceId face, Point3d foot, Vector3d normal, double reach,
        CancellationToken cancellationToken = default)
    {
        var entity = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        if (!foot.IsFinite || !EntryRiseQueries.TryGetUnitDirection(normal, out _) || !double.IsFinite(reach))
            return 0;
        var prepared = PrepareRayQueries();
        return ScanEntryRays(face, entity, foot, normal, reach, prepared, cancellationToken);
    }

    /// <summary>Measures the maximum entry rise of a spline face within a circular reach.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="foot">The reference point on the support.</param>
    /// <param name="faceNormal">The reference outward normal of the face at the foot.</param>
    /// <param name="normal">The unit axis of the cylindrical reach.</param>
    /// <param name="reach">The radius of the cylindrical reach.</param>
    /// <param name="tolerance">The spatial trim tolerance and subdivision slack.</param>
    /// <param name="parameterDomain">An optional subdomain of the face's parameter chart.</param>
    /// <param name="cancellationToken">Cancels sampling and subdivision.</param>
    /// <returns>The measured rise, or null when the face support or seed cannot be resolved.</returns>
    /// <remarks>Polar Newton samples and Bézier bounds locate the rise on the support. If the peak is trimmed away, ray
    /// sampling and a search from the foot give the rise over the retained face.</remarks>
    public double? GetSplineEntryRise(BrepFaceId face, Point3d foot, Vector3d faceNormal, Vector3d normal, double reach,
        double tolerance, Bounds2d? parameterDomain = null, CancellationToken cancellationToken = default)
    {
        var entity = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        if (!foot.IsFinite || !faceNormal.IsFinite || !EntryRiseQueries.TryGetUnitDirection(normal, out _) ||
            !(reach >= 0 && double.IsFinite(reach)) || !(tolerance >= 0 && double.IsFinite(tolerance)))
            return null;
        var surface = entity.Surface;
        var active = surface.ActiveSurfaceBounds;
        var domain = parameterDomain ?? active;
        if (!domain.Min.IsFinite || !domain.Max.IsFinite || !(domain.Min.X < domain.Max.X && domain.Min.Y < domain.Max.Y) ||
            domain.Min.X < active.Min.X || domain.Min.Y < active.Min.Y || domain.Max.X > active.Max.X || domain.Max.Y > active.Max.Y)
            return null;
        try
        {
            return ReadSplineEntryRise();
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }

        double? ReadSplineEntryRise()
        {
            if (!surface.TryDropPoint(foot, out var drop, distanceTolerance: Math.Max(tolerance, 1e-3)))
                return null;
            var start = Clamp(drop.Parameters.X, drop.Parameters.Y);
            var initial = surface.EvaluateWithDerivatives(start.X, start.Y);
            var sense = initial.DerivativeU.Cross(initial.DerivativeV).Dot(faceNormal) >= 0 ? 1 : -1;
            var (x, y) = EntryRiseQueries.GetPlaneAxes(normal);
            var radiusSquared = reach * reach * (1 + 1e-6);
            var best = 0d;
            var bestUv = start;
            var bestPoint = foot;

            foreach (var ring in (ReadOnlySpan<double>)[.25, .5, .75, 1])
                for (var i = 0; i < 24; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var (sin, cos) = Math.SinCos(Math.Tau * i / 24);
                    var target = x.Scale(cos).Add(y.Scale(sin)).Scale(reach * ring);
                    var uv = start;
                    for (var j = 0; j < 5; j++)
                    {
                        var at = Evaluate(uv);
                        Consider(uv, at);
                        var error = target.Subtract(at.Point.OffsetFrom(foot).Subtract(normal.Scale(at.Height)));
                        if (error.Length <= 1e-6 * reach)
                            break;
                        var u = at.U.Subtract(normal.Scale(at.U.Dot(normal)));
                        var v = at.V.Subtract(normal.Scale(at.V.Dot(normal)));
                        var (j00, j01, j10, j11) = (u.Dot(x), v.Dot(x), u.Dot(y), v.Dot(y));
                        var determinant = j00 * j11 - j01 * j10;
                        if (Math.Abs(determinant) <= 1e-12 * u.Length * v.Length)
                            break;
                        var ex = error.Dot(x);
                        var ey = error.Dot(y);
                        uv = Clamp(uv.X + (j11 * ex - j01 * ey) / determinant, uv.Y + (-j10 * ex + j00 * ey) / determinant);
                    }
                    Consider(uv, Evaluate(uv));
                }

            for (var u = 0; u <= 8; u++)
                for (var v = 0; v <= 8; v++)
                {
                    var uv = new Point2d(domain.Min.X + (domain.Max.X - domain.Min.X) * u / 8,
                        domain.Min.Y + (domain.Max.Y - domain.Min.Y) * v / 8);
                    Consider(uv, Evaluate(uv));
                }
            var (du, dv) = ((domain.Max.X - domain.Min.X) * .05, (domain.Max.Y - domain.Min.Y) * .05);
            for (var i = 0; i < 16; i++)
            {
                var current = bestUv;
                foreach (var (u, v) in EntryRiseQueries.ProbeOffsets(du, dv))
                {
                    var uv = Clamp(current.X + u, current.Y + v);
                    Consider(uv, Evaluate(uv));
                }
                du *= .5;
                dv *= .5;
            }

            var patches = (domain == surface.ActiveSurfaceBounds ? surface : surface.Extract(domain)).DecomposeToBezierPatches();
            var stack = new Stack<(BSplineSurface Patch, int Depth)>();
            foreach (var patch in patches)
                stack.Push((patch, 0));
            for (var visits = 0; visits < 2048 && stack.TryPop(out var cell); visits++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (box, height) = ReadProjection(cell.Patch);
                var nearX = Math.Clamp(0, box.Min.X, box.Max.X);
                var nearY = Math.Clamp(0, box.Min.Y, box.Max.Y);
                if (height <= best + 1e-9 || nearX * nearX + nearY * nearY > radiusSquared)
                    continue;
                var bounds = cell.Patch.ActiveSurfaceBounds;
                var isFront = false;
                foreach (var point in (ReadOnlySpan<Point2d>)[bounds.Midpoint, bounds.Min, new(bounds.Max.X, bounds.Min.Y),
                    new(bounds.Min.X, bounds.Max.Y), bounds.Max])
                {
                    var sample = Evaluate(point);
                    Consider(point, sample);
                    isFront |= sample.NormalDot >= -1e-6;
                }
                var farX = Math.Max(Math.Abs(box.Min.X), Math.Abs(box.Max.X));
                var farY = Math.Max(Math.Abs(box.Min.Y), Math.Abs(box.Max.Y));
                var inside = farX * farX + farY * farY <= radiusSquared;
                if (cell.Depth < 10 && height > best + Math.Max(tolerance, 1e-4) && (isFront || !inside || cell.Depth < 4))
                {
                    var middle = bounds.Midpoint;
                    var (a, b) = (cell.Depth & 1) == 0 ? cell.Patch.SplitU(middle.X) : cell.Patch.SplitV(middle.Y);
                    stack.Push((a, cell.Depth + 1));
                    stack.Push((b, cell.Depth + 1));
                }
                else if (inside && isFront && height > best)
                    best = height;
            }

            if (best <= 0)
                return best;
            var prepared = PrepareRayQueries();
            var trims = prepared.ReadRegion(face);
            if (trims.Contains(bestUv, tolerance, bestPoint))
                return best;
            var trimmed = ScanEntryRays(face, entity, foot, normal, reach, prepared, cancellationToken);
            var (lo, hi) = (0d, 1d);
            for (var i = 0; i < 8; i++)
            {
                var step = .5 * (lo + hi);
                var uv = new Point2d(start.X + (bestUv.X - start.X) * step, start.Y + (bestUv.Y - start.Y) * step);
                var at = Evaluate(uv);
                if (at.RadialSquared <= radiusSquared && at.NormalDot >= -1e-6 && trims.Contains(uv, tolerance, at.Point))
                {
                    lo = step;
                    trimmed = Math.Max(trimmed, at.Height);
                }
                else
                    hi = step;
            }
            return trimmed;

            Point2d Clamp(double u, double v) => new(Math.Clamp(u, domain.Min.X, domain.Max.X), Math.Clamp(v, domain.Min.Y, domain.Max.Y));

            (Point3d Point, Vector3d U, Vector3d V, double Height, double RadialSquared, double NormalDot) Evaluate(Point2d uv)
            {
                var (point, u, v) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
                var offset = point.OffsetFrom(foot);
                var height = offset.Dot(normal);
                var radialSquared = Math.Max(0, offset.LengthSquared - height * height);
                var normalDot = EntryRiseQueries.TryGetUnitDirection(u.Cross(v).Scale(sense), out var surfaceNormal)
                    ? surfaceNormal.Dot(normal) : 0;
                return (point, u, v, height, radialSquared, normalDot);
            }

            void Consider(Point2d uv, (Point3d Point, Vector3d U, Vector3d V, double Height, double RadialSquared, double NormalDot) at)
            {
                if (at.Height > best && at.RadialSquared <= radiusSquared && at.NormalDot >= -1e-6)
                    (best, bestUv, bestPoint) = (at.Height, uv, at.Point);
            }

            (Bounds2d Box, double Height) ReadProjection(BSplineSurface patch)
            {
                var minX = double.PositiveInfinity;
                var maxX = double.NegativeInfinity;
                var minY = double.PositiveInfinity;
                var maxY = double.NegativeInfinity;
                var height = double.NegativeInfinity;
                foreach (var point in patch.ControlPoints)
                {
                    var relative = point.OffsetFrom(foot);
                    var alongX = relative.Dot(x);
                    var alongY = relative.Dot(y);
                    minX = Math.Min(minX, alongX);
                    maxX = Math.Max(maxX, alongX);
                    minY = Math.Min(minY, alongY);
                    maxY = Math.Max(maxY, alongY);
                    height = Math.Max(height, relative.Dot(normal));
                }
                return (new(minX, minY, maxX, maxY), height);
            }
        }
    }

    /// <summary>Finds the lowest sampled axial station where material resumes after an air gap inside a hole column.</summary>
    /// <param name="origin">The origin of the entry column.</param>
    /// <param name="normal">The unit direction into the search column.</param>
    /// <param name="reach">The radial extent of the column.</param>
    /// <param name="top">The exclusive upper axial station.</param>
    /// <param name="slack">The probe and minimum separation allowance.</param>
    /// <param name="cancellationToken">Cancels ray and material queries.</param>
    /// <returns>The first observed re-entry station, or null when none of the sampled rays re-enter material.</returns>
    public double? GetEntryColumnReentry(Point3d origin, Vector3d normal, double reach, double top, double slack,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(reach > 0 && double.IsFinite(reach) && top > 0 && double.IsFinite(top)) ||
            !origin.IsFinite || !EntryRiseQueries.TryGetUnitDirection(normal, out _) || !double.IsFinite(slack))
            return null;
        var prepared = PrepareRayQueries();
        var probe = Math.Max(10 * slack, 1e-4);
        var zone = Tolerance;
        var separation = Math.Max(Math.Max(2 * slack, 2 * zone), 1e-5);
        var best = double.PositiveInfinity;
        ReadLine(origin);
        foreach (var ring in (ReadOnlySpan<double>)[.25, .5, .75, .95])
            foreach (var point in EntryRiseQueries.SampleRing(origin, normal, reach, ring, 16))
                ReadLine(point);
        return double.IsFinite(best) ? best : null;

        void ReadLine(Point3d point)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepFaceHit[] hits;
            try
            {
                hits = prepared.FindFaceHits(point.Along(normal, -probe), normal);
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return;
            }
            var stations = new List<double>(hits.Length + 2) { 0 };
            foreach (var hit in hits)
            {
                var height = hit.Distance - probe;
                if (height > 0 && height < top)
                    stations.Add(height);
            }
            stations.Add(top);
            stations.Sort();
            var from = 0d;
            var sawAir = false;
            for (var i = 1; i < stations.Count; i++)
            {
                var to = stations[i];
                if (to - from <= separation)
                    continue;
                if (from >= best)
                    break;
                if (FindRegion(point.Along(normal, .5 * (from + to))) is { } region)
                {
                    if (region.IsVoid || region.IsExterior)
                        sawAir = true;
                    else if (sawAir)
                    {
                        best = from;
                        return;
                    }
                }
                from = to;
            }
        }

        BrepRegion? FindRegion(Point3d point)
        {
            try
            {
                var location = ClassifyPoint(point, true, zone, zone);
                return location.Region is { } region ? GetRegion(region) : null;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return null;
            }
        }
    }

    private double ScanEntryRays(BrepFaceId face, BrepFace entity, Point3d foot, Vector3d normal, double reach,
        PreparedBrepRayQueries prepared, CancellationToken cancellationToken)
    {
        var (x, y) = EntryRiseQueries.GetPlaneAxes(normal);
        var sides = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        var tolerance = Math.Max(Tolerance, entity.Tolerance);
        var best = Fire(foot);
        var angleOfBest = 0d;
        var rim = false;
        foreach (var ring in (ReadOnlySpan<double>)[.5, 1])
            for (var i = 0; i < 16; i++)
            {
                var angle = Math.Tau * i / 16;
                var height = Fire(EntryRiseQueries.GetRingPoint(foot, x, y, reach * ring, angle));
                if (height > best)
                    (best, angleOfBest, rim) = (height, angle, ring == 1);
            }
        if (rim && best > 0)
        {
            var step = Math.Tau / 16;
            best = Math.Max(best, EntryRiseQueries.Maximize(angleOfBest - step, angleOfBest + step, 10,
                angle => Fire(EntryRiseQueries.GetRingPoint(foot, x, y, reach, angle))));
        }
        return best;

        double Fire(Point3d origin)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                var height = 0d;
                foreach (var hit in prepared.FindFaceHits(origin, normal))
                {
                    if (hit.Face != face || !(hit.Distance > height && double.IsFinite(hit.Distance)))
                        continue;
                    if (!Allows(hit.Point))
                        continue;
                    height = hit.Distance;
                }
                return height;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return 0;
            }
        }

        bool Allows(Point3d point)
        {
            try
            {
                return sides[face.Index] is not { } reversed ||
                    !TryGetFaceNormalAtPoint(new(face, reversed), point, tolerance, out var outward) || outward.Direction.Dot(normal) >= -1e-6;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return true;
            }
        }
    }
}
