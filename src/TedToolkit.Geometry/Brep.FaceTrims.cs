// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/trim.rs and topology/brep/p10.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A fragment of a split face and a point strictly inside its trims.</summary>
/// <param name="Face">The face ID in the result body.</param>
/// <param name="Interior">The interior point in model coordinates.</param>
public readonly record struct BrepTrimRegion(BrepFaceId Face, Point3d Interior);

public sealed partial class Brep
{
    private sealed record FaceCutGuide(BSplineCurve Spatial, CurveOnSurface Trace, double? PeriodicStart = null)
    {
        internal List<ParameterInterval> Installed { get; } = [];
    }

    /// <summary>Partitions one face along curves on its support, retaining all resulting regions.</summary>
    /// <param name="face">The face to partition.</param>
    /// <param name="curves">From one to 4096 bounded curves on the face. Curves may be supplied in any direction.</param>
    /// <param name="tolerance">The distance tolerance in model units, from 1e-9 through 1000.</param>
    /// <param name="cancellationToken">Cancels the partition.</param>
    /// <returns>A new body and its face fragments, or null if the curves do not partition the face.</returns>
    /// <remarks>Supports straight networks on polygonal affine faces and recoverable UV traces that divide a
    /// face between boundary contacts or form an interior loop. Circular cuts on cylindrical and conical walls
    /// use the supporting isocurve's parameters and retain the cutter's start and end sites. The input remains unchanged.</remarks>
    /// <exception cref="ArgumentException">The selection is empty, too large, or contains an unbounded or null curve.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is out of range.</exception>
    /// <exception cref="NotSupportedException">The face and cutting curves require a different trim arrangement.</exception>
    /// <exception cref="OperationCanceledException">The partition was canceled.</exception>
    public (Brep Body, ImmutableArray<BrepTrimRegion> Regions)? SplitFaceByCurves(BrepFaceId face,
        ReadOnlySpan<ICurve3d> curves, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        if (curves.Length is < 1 or > 4096)
            throw new ArgumentException("Supply between one and 4096 curves.", nameof(curves));
        if (!(tolerance is >= 1e-9 and <= 1000))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        foreach (var curve in curves)
            if (curve is null || !double.IsFinite(curve.DomainEnd - curve.DomainStart) || curve.DomainEnd <= curve.DomainStart)
                throw new ArgumentException("Each cutter must be nonnull with a finite, increasing domain.", nameof(curves));

        var effectiveTolerance = Math.Max(Tolerance, tolerance);
        return BrepStitcher.TrySplitFaceByPlanarLines(this, face, curves, effectiveTolerance, cancellationToken, out var planar)
            ? planar : SplitFaceByTraces(face, curves, effectiveTolerance, cancellationToken);
    }

    private (Brep Body, ImmutableArray<BrepTrimRegion> Regions)? SplitFaceByTraces(BrepFaceId id,
        ReadOnlySpan<ICurve3d> cutters, double tolerance, CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var pending = new List<FaceCutGuide>();
        foreach (var cutter in cutters)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var domain = new ParameterInterval(cutter.DomainStart, cutter.DomainEnd);
            if (cutter.ApproximateLength(10, domain) < tolerance)
                continue;
            if (ReadPeriodicCircleCuts(face, cutter, tolerance, cancellationToken) is { } periodic)
            {
                pending.AddRange(periodic);
                continue;
            }
            var spatial = BrepCurveGeometry.ToBoundedSpline(cutter, domain, tolerance);
            if (ReadCutterTrace(face, cutter, spatial, tolerance, cancellationToken) is { } trace)
                pending.Add(new(spatial, trace));
        }

        return SplitFaceByTraces(id, pending, tolerance, cancellationToken);
    }

    private (Brep Body, ImmutableArray<BrepTrimRegion> Regions)? SplitFaceByTraces(BrepFaceId id,
        List<FaceCutGuide> pending, double tolerance, CancellationToken cancellationToken, bool nativeSweepGuideOrder = false)
    {
        var body = this;
        var fragments = new List<BrepFaceId> { id };
        while (pending.Count != 0)
        {
            var deferred = new List<FaceCutGuide>();
            var applied = false;
            foreach (var guide in pending)
            {
                // A bridge between two loops can make another interval eligible on the same face.
                // Restart classification after each edit because the face may have acquired new trims.
                bool unfinished;
                bool inserted;
                do
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    inserted = false;
                    unfinished = false;
                    foreach (var fragment in fragments)
                    {
                        var intervals = body.ClassifyFaceCurve(fragment, guide.Trace, tolerance, cancellationToken).Intervals;
                        foreach (var part in intervals)
                        {
                            if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                                guide.Installed.Any(range => range.Contains(part.Midpoint.Parameter)))
                                continue;
                            // SolidCore retains the traversal of an individual open cutter at isolated self-crossings.
                            if (body.InstallTrimSection(fragment, guide.Spatial, guide.Trace, part, tolerance, cancellationToken,
                                    preserveOpenSelfCrossings: true, nativeSweepGuideOrder: nativeSweepGuideOrder) is not { } cut)
                            {
                                unfinished = true;
                                continue;
                            }
                            body = guide.PeriodicStart is { } start && part.Parameters.Min < start && start < part.Parameters.Max
                                ? cut.Body.RestorePeriodicCutStart(cut.Edge, start, cancellationToken) : cut.Body;
                            if (cut.NewFace is { } next)
                                fragments.Add(next);
                            guide.Installed.Add(part.Parameters);
                            inserted = applied = true;
                            break;
                        }
                        if (inserted)
                            break;
                    }
                }
                while (inserted);
                if (unfinished)
                    deferred.Add(guide);
            }
            if (!applied && deferred.Count != 0)
            {
                if (body.InstallConnectedTrimPath(fragments, deferred, tolerance, cancellationToken) is not { } path)
                    return null;
                body = path.Body;
                if (path.NewFace is { } next)
                    fragments.Add(next);
            }
            pending = deferred;
        }
        if (fragments.Count == 1)
            return null;

        var regions = ImmutableArray.CreateBuilder<BrepTrimRegion>(fragments.Count);
        foreach (var fragment in fragments)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!body.TryGetFaceInteriorPoint(fragment, out var point))
                throw new ArithmeticException("An interior point could not be found for a face fragment.");
            regions.Add(new(fragment, point.Point));
        }
        return (body, regions.MoveToImmutable());
    }
}
