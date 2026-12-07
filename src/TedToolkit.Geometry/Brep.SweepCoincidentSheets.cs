// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincident non-solid face selection from boolean/merge/p4.rs::coincident_keep.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? RemoveCoincidentSweepSheets(Brep primary, Brep sheets, double tolerance,
        CancellationToken cancellationToken)
    {
        var primaryRectangles = new List<(BSplineSurface Surface, Bounds2d Domain, Bounds3d Bounds)>();
        foreach (var face in primary._faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadSweepRectangularDomain(primary, face) is { } domain)
                primaryRectangles.Add((face.Surface, domain, face.Surface.GetControlNetBounds()));
        }
        if (primaryRectangles.Count == 0)
            return sheets;

        var keep = new bool[sheets._faces.Length];
        for (var i = 0; i < keep.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = sheets._faces[i];
            keep[i] = ReadSweepRectangularDomain(sheets, face) is not { } domain || !IsCovered(face.Surface, domain);
        }
        var retained = keep.Count(value => value);
        return retained == keep.Length ? sheets : retained == 0 ? null :
            BrepStitcher.KeepFaces(sheets, keep, out _, out _, keepRadialOrder: true, keepWires: false);

        bool IsCovered(BSplineSurface sheet, Bounds2d domain)
        {
            var cover = new List<Bounds2d>();
            var bounds = sheet.GetControlNetBounds().Expand(tolerance);
            foreach (var stock in primaryRectangles)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!bounds.TryIntersect(stock.Bounds, out _))
                    continue;
                var overlap = SurfaceIntersections.ReadCoincidentRuledRectangles(stock.Surface, stock.Domain, sheet, domain,
                    tolerance);
                foreach (var pair in overlap)
                    if (stock.Domain.Contains(pair.FirstDomain.Min) && stock.Domain.Contains(pair.FirstDomain.Max) &&
                        domain.TryIntersect(pair.SecondDomain, out var patch) && patch.Width > 0 && patch.Height > 0)
                    {
                        if (patch == domain)
                            return true;
                        cover.Add(patch);
                    }
            }
            return CoversSweepRectangle(domain, cover);
        }
    }

    private static Bounds2d? ReadSweepRectangularDomain(Brep owner, BrepFace face)
    {
        var domain = face.Surface.ActiveSurfaceBounds;
        if (face.Loops.IsEmpty)
            return domain;
        var trims = CertifiedFaceTrims.TryCreate(owner, face);
        return trims is not null && trims.OuterBounds.TryIntersect(domain, out var trimmed) &&
            trimmed.Width > 0 && trimmed.Height > 0 && trims.CoversRectangle(trimmed) ? trimmed : null;
    }

    private static bool CoversSweepRectangle(Bounds2d domain, List<Bounds2d> cover)
    {
        if (cover.Count < 2)
            return false;
        // Each slab between U breakpoints must have a continuous V cover. Strict coverage keeps
        // exposed slivers and gaps out of the absorption path.
        var breaks = cover.SelectMany(patch => new[] { patch.Min.X, patch.Max.X })
            .Append(domain.Min.X).Append(domain.Max.X).Distinct().Order().ToArray();
        var byV = cover.OrderBy(patch => patch.Min.Y).ToArray();
        for (var i = 1; i < breaks.Length; i++)
        {
            var limit = domain.Min.Y;
            foreach (var patch in byV)
            {
                if (patch.Min.Y > limit)
                    break;
                if (patch.Min.X <= breaks[i - 1] && patch.Max.X >= breaks[i])
                    limit = Math.Max(limit, patch.Max.Y);
                if (limit >= domain.Max.Y)
                    break;
            }
            if (limit < domain.Max.Y)
                return false;
        }
        return true;
    }
}
