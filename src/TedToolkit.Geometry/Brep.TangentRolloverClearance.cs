// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts rail_within_face and rail_clear_of in blend/fillet_executive/session/tangent_rollover.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Certifies clearance from a fitted tangent rollover rail to the faces bordering its destination.</summary>
    /// <param name="destination">The face to which the continuous rail was fitted.</param>
    /// <param name="rail">The spatial spline of the fitted rail.</param>
    /// <param name="fitTolerance">The finite nonnegative upper bound on the fit error in model units.</param>
    /// <param name="cancellationToken">Cancels the bound refinement.</param>
    /// <returns>True when the midpoint is on the face interior and the required separation is proved along the rail.</returns>
    /// <remarks>The caller supplies the support fit. The clearance calculation uses the neighboring surfaces over
    /// their UV rectangles and includes the fit tolerance and twice the largest destination edge tolerance.
    /// Each term is floored at the body tolerance. A free edge or an inconclusive distance bound prevents certification.
    /// A periodic seam with the same face on both sides contributes no neighbor.</remarks>
    /// <exception cref="ArgumentNullException">The rail is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or fit tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool CertifyTangentRolloverRailClearance(BrepFaceId destination, BSplineCurve rail, double fitTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(rail);
        var face = RequireFaceForQuery(destination);
        if (!(fitTolerance >= 0 && double.IsFinite(fitTolerance)))
            throw new ArgumentOutOfRangeException(nameof(fitTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        const int maximumPieces = 512;
        const int maximumDepth = 24;
        var fit = Math.Max(fitTolerance, Tolerance);
        var zone = Tolerance;
        var neighbors = new HashSet<BrepFaceId>();
        foreach (var edge in GetFaceEdgeIds(destination))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var useCount = 0;
            var hasNeighbor = false;
            foreach (var side in GetRadialEdgeUses(edge))
            {
                if (side.Face == destination)
                    useCount++;
                else
                {
                    neighbors.Add(side.Face);
                    hasNeighbor = true;
                }
            }
            if (!hasNeighbor && useCount < 2)
                return false;
            zone = Math.Max(zone, GetEdge(edge).Tolerance);
        }
        var gap = ((Interval)fit + (Interval)zone * 2).High;
        if (!double.IsFinite(gap))
            return false;

        try
        {
            var interval = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
            var midpoint = rail.Evaluate(interval.Midpoint);
            if (!new SurfaceProjector(face.Surface).TryProject(midpoint, out var projected, fit) ||
                ClassifyFaceUv(destination, projected.Parameters, Tolerance).Location != BrepFacePointLocation.Interior ||
                !CertifiedCurveSegments.TryReadProfile(rail, interval, out var pieces))
                return false;

            foreach (var id in neighbors)
            {
                var other = GetFace(id);
                var surface = other.Surface;
                var domain = surface.ActiveSurfaceBounds;
                if (CertifiedFaceTrims.TryCreate(this, other) is { } trims &&
                    trims.OuterBounds.TryIntersect(domain, out var bounded))
                    domain = bounded;
                var deviation = other.ProceduralBlend?.FormDeviationBound ?? other.ProceduralSweep?.FormDeviationBound ?? 0;
                var pending = new Stack<(RoundedSplineControl[] Net, int Depth)>();
                foreach (var net in pieces)
                    pending.Push((net, 0));
                for (var examined = 0; pending.TryPop(out var piece); examined++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (examined >= maximumPieces || !TryEnclose(piece.Net, out var center, out var radius))
                        return false;
                    var want = Math.BitIncrement(((Interval)radius + gap).High);
                    if (!double.IsFinite(want))
                        return false;
                    var lower = surface.GetDefinitionDistanceLowerBound(center, want, domain, deviation);
                    if (((Interval)lower - radius).Low > gap)
                        continue;
                    if (piece.Depth >= maximumDepth || piece.Net.Length == 1)
                        return false;
                    var (left, right) = BSplineSurface.BisectControlGrid(piece.Net, piece.Net.Length - 1, 0, alongU: true);
                    pending.Push((right, piece.Depth + 1));
                    pending.Push((left, piece.Depth + 1));
                }
            }
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }

        static bool TryEnclose(RoundedSplineControl[] net, out Point3d center, out double radius)
        {
            center = default;
            radius = double.PositiveInfinity;
            var hull = net[0].Project();
            foreach (var control in net.AsSpan(1))
            {
                var point = control.Project();
                hull = new(hull.X.Hull(point.X), hull.Y.Hull(point.Y), hull.Z.Hull(point.Z));
            }
            if (!hull.IsFinite)
                return false;
            center = new(double.Lerp(hull.X.Low, hull.X.High, .5), double.Lerp(hull.Y.Low, hull.Y.High, .5),
                double.Lerp(hull.Z.Low, hull.Z.High, .5));
            radius = (hull - new RoundedVector3d(center)).ScaledLength().High;
            return double.IsFinite(radius);
        }
    }
}
