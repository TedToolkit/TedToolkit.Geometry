// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cavity witnesses and region selection in solidcore/src/offset/offset_executive/{cavity,p2}.rs.

namespace TedToolkit.Geometry;

/// <summary>Counts source boundary hits in both normal directions from an inset region's faces.</summary>
/// <param name="Behind">The number of face uses with a source boundary one wall distance behind them.</param>
/// <param name="Ahead">The number of face uses with a source boundary one wall distance ahead of them.</param>
public readonly record struct BrepInsetCavity(int Behind, int Ahead)
{
    /// <summary>Gets whether the region has a behind-boundary witness and no ahead-boundary witness.</summary>
    public bool IsCavity => Behind > 0 && Ahead == 0;
}

public sealed partial class Brep
{
    /// <summary>Builds the selected cavity of a merged inward solid offset as a manifold solid.</summary>
    /// <param name="inset">The merged inset snapshot that supplies the candidate regions and their interfaces.</param>
    /// <param name="wall">The finite positive inward offset distance.</param>
    /// <param name="cancellationToken">Cancels region selection or boundary assembly.</param>
    /// <returns>The selected material volume, which can contain disconnected solid components.</returns>
    /// <remarks>Only faces between retained and discarded regions contribute to the assembled boundary.</remarks>
    /// <exception cref="ArgumentNullException">The inset snapshot is missing.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The wall distance is invalid.</exception>
    /// <exception cref="ArithmeticException">A probe or distance cannot be represented.</exception>
    /// <exception cref="InvalidOperationException">There is no finite region or the retained boundary cannot form a manifold solid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep BuildInsetCavity(Brep inset, double wall, CancellationToken cancellationToken = default)
    {
        var regions = GetInsetRegionsToKeep(inset, wall, cancellationToken);
        if (regions.Length == 0)
            throw new InvalidOperationException("An inset cavity requires at least one finite region.");
        var retained = new bool[inset._regions.Length];
        foreach (var region in regions)
            retained[region.Index] = true;

        var shellOfSide = inset.ReadFaceSideShells();
        var boundary = new List<BrepFaceUse>();
        for (var i = 0; i < inset._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var first = shellOfSide[2 * i];
            var second = shellOfSide[2 * i + 1];
            if (first < 0 || second < 0)
                throw new InvalidOperationException("An inset face has no region on one of its sides.");
            var keepsFirst = retained[inset._shells[first].Region.Index];
            var keepsSecond = retained[inset._shells[second].Region.Index];
            if (keepsFirst != keepsSecond)
                boundary.Add(new(new(i), IsReversed: keepsFirst));
        }
        if (boundary.Count == 0)
            throw new InvalidOperationException("The selected inset regions have no material boundary.");
        return AssembleBooleanBoundary(inset, CreateEmptyBody(inset.Tolerance), [.. boundary], [], [], inset.Tolerance, cancellationToken);
    }

    /// <summary>Selects the finite regions to retain when closing a merged inward solid offset.</summary>
    /// <param name="inset">The merged inset snapshot that supplies the candidate regions.</param>
    /// <param name="wall">The finite positive inward offset distance.</param>
    /// <param name="cancellationToken">Cancels region selection or the individual face probes.</param>
    /// <returns>Region IDs in snapshot order. Only qualifying cavity regions are retained when a choice is supported.</returns>
    /// <remarks>A lone finite region is retained without probes. If no finite region qualifies, the default keeps
    /// every finite region for manifold reconstruction.</remarks>
    /// <exception cref="ArgumentNullException">The inset snapshot is missing.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The wall distance is invalid.</exception>
    /// <exception cref="ArithmeticException">A probe or distance cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepRegionId[] GetInsetRegionsToKeep(Brep inset, double wall, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(inset);
        if (!(wall > 0 && double.IsFinite(wall)))
            throw new ArgumentOutOfRangeException(nameof(wall));
        cancellationToken.ThrowIfCancellationRequested();

        var finite = new List<BrepRegionId>();
        for (var index = 0; index < inset.Regions.Length; index++)
            if (!inset.Regions[index].IsExterior)
                finite.Add(new(index));
        if (finite.Count < 2)
            return [.. finite];

        var cavities = new List<BrepRegionId>();
        foreach (var region in finite)
            if (CheckInsetCavity(inset, region, wall, cancellationToken).IsCavity)
                cavities.Add(region);
        return cavities.Count > 0 ? [.. cavities] : [.. finite];
    }

    /// <summary>Checks a finite region of an inset for evidence that it belongs to the cavity.</summary>
    /// <param name="inset">The merged inset snapshot that contains the candidate region.</param>
    /// <param name="region">A finite region in the inset snapshot.</param>
    /// <param name="wall">The finite positive wall distance.</param>
    /// <param name="cancellationToken">Cancels between individual face probes.</param>
    /// <returns>The source boundary hits ahead of and behind the region's oriented faces.</returns>
    /// <remarks>A probe starts at one interior point on each usable face. Faces already on the source
    /// boundary are skipped. Boundary hits use ten times the source snapshot's modeling tolerance.</remarks>
    /// <exception cref="ArgumentNullException">The inset snapshot is missing.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The region is outside the inset snapshot or the wall distance is invalid.</exception>
    /// <exception cref="ArgumentException">The region is exterior.</exception>
    /// <exception cref="ArithmeticException">A probe or distance cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepInsetCavity CheckInsetCavity(Brep inset, BrepRegionId region, double wall, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(inset);
        if ((uint)region.Index >= (uint)inset.Regions.Length)
            throw new ArgumentOutOfRangeException(nameof(region));
        if (!(wall > 0 && double.IsFinite(wall)))
            throw new ArgumentOutOfRangeException(nameof(wall));
        var candidate = inset.GetRegion(region);
        if (candidate.IsExterior)
            throw new ArgumentException("Select a finite region of the inset.", nameof(region));
        cancellationToken.ThrowIfCancellationRequested();
        var hit = 10 * Tolerance;
        if (!double.IsFinite(hit))
            throw new ArithmeticException("The source boundary hit tolerance is outside the finite range.");

        var behind = 0;
        var ahead = 0;
        foreach (var shell in candidate.Shells)
        foreach (var use in inset.GetShell(shell).Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!inset.TryGetFaceInteriorPoint(use.Face, out var site) ||
                !inset.GetFace(use.Face).Surface.TryEvaluateNormal(site.SurfaceParameters.X, site.SurfaceParameters.Y, out var normal) ||
                OnSource(site.Point))
                continue;

            var signedWall = use.IsReversed ? -wall : wall;
            if (OnSource(site.Point.Along(normal, -signedWall)))
                behind++;
            if (OnSource(site.Point.Along(normal, signedWall)))
                ahead++;
        }
        return new(behind, ahead);

        bool OnSource(Point3d point)
        {
            if (!point.IsFinite)
                throw new ArithmeticException("An inset cavity probe is outside the finite coordinate range.");
            return ClosestPointTo(point, Tolerance) is { } nearest && nearest.Distance <= hit;
        }
    }
}
