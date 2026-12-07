// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the two-direction seam split in topology/face/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Partitions a face crossing both seams of a doubly periodic support.</summary>
    /// <param name="face">The face ID in this snapshot. One output patch retains this ID.</param>
    /// <param name="body">The partitioned body on success, or this snapshot.</param>
    /// <param name="newFaces">All additional face IDs on success, or an empty array.</param>
    /// <param name="cancellationToken">Cancels contact searches and topology editing.</param>
    /// <returns>Whether both seam directions were cut into valid output patches.</returns>
    /// <remarks>U is cut first. Trims that jump between equivalent chart sides can be lifted by whole
    /// periods before cutting. If the cuts meet, they share a single topological vertex.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside this snapshot.</exception>
    /// <exception cref="ArithmeticException">The trims or support cannot be resolved in double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryPartitionFaceAtPeriodicSeams(BrepFaceId face, out Brep body, out BrepFaceId[] newFaces,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        body = this;
        newFaces = [];
        var source = RequireFaceForQuery(face);
        var surface = source.Surface;
        if (!surface.IsPeriodic(SurfaceParameterAxis.V) || !surface.IsClosed(SurfaceParameterAxis.V, distanceTolerance: Tolerance))
            return false;

        if (!TryCutBothSeams(face, out var result, out var additional, cancellationToken))
        {
            if (!surface.IsPeriodic(SurfaceParameterAxis.U) ||
                !surface.IsClosed(SurfaceParameterAxis.U, distanceTolerance: Tolerance) ||
                !TryLiftPeriodicFaceLoops(face, source, out var lifted, cancellationToken) ||
                ReferenceEquals(lifted, this) ||
                !lifted.TryCutBothSeams(face, out result, out additional, cancellationToken))
                return false;
        }
        body = result;
        newFaces = additional;
        return true;
    }

    private bool TryCutBothSeams(BrepFaceId face, out Brep body, out BrepFaceId[] newFaces, CancellationToken cancellationToken)
    {
        body = this;
        newFaces = [];
        if (!TryPartitionFaceAtPeriodicSeam(face, SurfaceParameterAxis.U, deferTransverseSeam: true,
                out var candidate, out var firstPass, cancellationToken))
            return false;

        var added = new List<BrepFaceId>(firstPass);
        BrepFaceId[] patches = [face, .. firstPass];
        foreach (var patch in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (candidate.TryPartitionFaceAtPeriodicSeam(patch, SurfaceParameterAxis.V,
                    out var cut, out var additional, cancellationToken))
            {
                candidate = cut;
                added.AddRange(additional);
            }
            else if (!candidate.TryPlaceUncutVTrimsInChart(patch, out candidate, cancellationToken))
                return false;
        }

        if (added.Count == firstPass.Length)
            return false;
        body = candidate;
        newFaces = added.ToArray();
        return true;
    }

    private bool TryPlaceUncutVTrimsInChart(BrepFaceId face, out Brep body, CancellationToken cancellationToken)
    {
        body = this;
        var patch = GetFace(face);
        var domain = patch.Surface.ActiveSurfaceBounds;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var wrap = domain.V;
        BrepLoop[]? rewritten = null;
        for (var index = 0; index < patch.Loops.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = patch.Loops[index];
            var source = GetLoop(id);
            if (source.Vertex.HasValue)
                continue;
            var changed = false;
            var trims = new BrepTrim[source.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = source.GetTrim(i);
                trims[i] = WrapLiftedSeamTrim(trim, fixedU: false, wrap, resolution);
                var curve = trims[i].ParameterCurve;
                changed |= !ReferenceEquals(curve, trim.ParameterCurve);
                var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), resolution);
                foreach (var knot in spline.Knots)
                    if (spline.HasPointQueryBreak(knot))
                        return false;
            }
            var loop = changed ? new BrepLoop(trims) : source;
            var winding = index == 0 ? BrepLoopOrientation.Counterclockwise : BrepLoopOrientation.Clockwise;
            if (ReadLoopOrientation(loop, resolution, cancellationToken, requireConnected: true, out var bounds) != winding ||
                !domain.Contains(bounds.Min, resolution * 8) || !domain.Contains(bounds.Max, resolution * 8))
                return false;
            if (changed)
            {
                rewritten ??= (BrepLoop[])_loops.Clone();
                rewritten[id.Index] = loop;
            }
        }

        if (rewritten is not null)
            body = new(_vertices, _edges, rewritten, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return true;
    }

    private static BSplineCurve? LiftPeriodicIsoCurve(BSplineCurve curve, ParameterInterval domain, ParameterInterval range)
    {
        // Keep the first seam edge in the transverse UV chart so the second cut can subdivide both uses.
        var period = domain.Length;
        if (range.Length > period)
            return null;
        var turn = Math.Floor((range.Min - domain.Min) / period);
        var bandStart = Math.FusedMultiplyAdd(turn, period, domain.Min);
        var bandEnd = bandStart + period;
        var firstEnd = Math.Min(bandEnd, range.Max);
        var start = domain.Clamp(domain.Min + (range.Min - bandStart));
        var end = firstEnd == bandEnd ? domain.Max : domain.Clamp(domain.Min + (firstEnd - bandStart));
        if (!(firstEnd > range.Min && end > start))
            return null;
        var first = curve.Extract(new(start, end)).Reparameterize(new(range.Min, firstEnd));
        if (range.Max == firstEnd)
            return first;
        var remainder = domain.Min + (range.Max - firstEnd);
        if (!(domain.Min < remainder && remainder <= domain.Max))
            return null;
        var second = curve.Extract(new(domain.Min, remainder)).Reparameterize(new(firstEnd, range.Max));
        return JoinConsecutiveClampedSpans([first, second]);
    }
}
