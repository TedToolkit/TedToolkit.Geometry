// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the trim-side branch of process_full_roll_over, calc_cliff_rail_int_edge, and trim_cliff_rails.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Replaces a closed cliff guide face by trimming its adjacent faces against a blend surface.</summary>
    /// <param name="blend">The bounded surface that supplies the replacement face.</param>
    /// <param name="firstBoundaryUse">An occurrence in the original guide face's single loop.</param>
    /// <param name="body">The closed solid on success.</param>
    /// <param name="reverseBoundary">Whether the guide runs against the loop's natural traversal.</param>
    /// <param name="tolerance">The finite positive distance tolerance for contacts and sewing.</param>
    /// <param name="cancellationToken">Cancels intersection, face partitions, and validation.</param>
    /// <returns>True when the blend cuts each original side, the guide-side regions can be removed,
    /// and the replacement sews to the remaining shell.</returns>
    /// <remarks>Each junction uses the first intrinsic contact on the original crossing edge. That contact
    /// must lie inside the modeled edge. Both adjacent side cuts use it as an endpoint. On each partition,
    /// the fragment containing the old guide edge is removed. The other fragment retains its original support.</remarks>
    /// <exception cref="ArgumentNullException">The blend is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A guide index or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryReplaceGuideFaceByTrimmingCliffSides(BSplineSurface blend, BrepEdgeUseReference firstBoundaryUse,
        [NotNullWhen(true)] out Brep? body, bool reverseBoundary = false, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(blend);
        if ((uint)firstBoundaryUse.Face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(firstBoundaryUse));
        if (!(tolerance > 0 && tolerance <= SurfaceParameterCurves.MaximumTolerance && tolerance / 100 > 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        body = null;
        var guide = GetFace(firstBoundaryUse.Face);
        if (!IsManifoldSolid || guide.Loops.Length != 1)
            return false;
        var count = GetLoop(guide.Loops[0]).TrimCount;
        if (!TryReadCliffBoundary(firstBoundaryUse, count, reverseBoundary, closed: true, cancellationToken, out var sides))
            return false;

        try
        {
            var contacts = new Point3d[sides.Length];
            for (var i = 0; i < sides.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = sides[i].Crossing!.Value;
                if (!TryReadCliffCrossing(id, blend, tolerance, cancellationToken, out var hit))
                    return false;
                var range = GetEdge(id).Interval;
                if (!(range.Min < hit.EdgeParameter && hit.EdgeParameter < range.Max))
                    return false;
                contacts[i] = hit.Point;
            }

            var divided = this;
            var capBoundary = new SurfaceParameterEdgeUse[sides.Length];
            var discard = new BrepFaceId[sides.Length + 1];
            discard[0] = firstBoundaryUse.Face;
            var faceTol = Math.Max(tolerance, Tolerance);
            for (var i = 0; i < sides.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var side = sides[i];
                var face = divided.GetFace(side.Face);
                var from = contacts[(i + sides.Length - 1) % sides.Length];
                if (!TrySectionCliffRail(blend, face.NurbsForm, from, contacts[i], tolerance, cancellationToken, out var rail))
                    return false;
                var trace = new CurveOnSurface(face.Surface, rail.SecondParameters);
                if (divided.SplitFaceByTraces(side.Face, new List<FaceCutGuide> { new(rail.Curve, trace) },
                        faceTol, cancellationToken) is not { } split || split.Regions.Length != 2)
                    return false;
                var first = split.Body.GetFaceEdgeIds(split.Regions[0].Face).Contains(side.Edge);
                var second = split.Body.GetFaceEdgeIds(split.Regions[1].Face).Contains(side.Edge);
                if (first == second)
                    return false;
                discard[i + 1] = split.Regions[first ? 0 : 1].Face;
                divided = split.Body;
                capBoundary[i] = CliffUse(rail.Curve, rail.FirstParameters);
            }
            if (!TryBuildCliffSheet(blend, capBoundary, tolerance, cancellationToken, out var cap) ||
                !cap.CertifyTrimmedSurfaceLifts(tolerance, cancellationToken))
                return false;
            var retained = divided.RemoveFaces(discard, cancellationToken);
            return TryCloseCliffOpening(retained, cap, count, tolerance, cancellationToken, out body);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }
}
