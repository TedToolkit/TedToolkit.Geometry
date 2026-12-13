// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool BoreLedgeSecondClears(Brep first, BoreLedgePairSite site, ConvexBoreLedgeRound pass,
        BoreLedgeSecondGeometry geometry, double clipStart, double limit, CancellationToken token)
    {
        var torus = geometry.Torus;
        var straight = geometry.Straight.Surface;
        var oldRound = first.GetFace(pass.Round).Surface;
        var oldDomain = oldRound.ActiveSurfaceBounds;
        var oldBore = first.GetFace(pass.Bore);
        var oldArc = first.GetEdge(pass.CliffArc);
        var boreUse = first.GetRadialEdgeUses(pass.CliffArc).ToArray().Single(use => use.Face == pass.Bore);
        var oldTrim = first.GetLoop(oldBore.Loops[boreUse.LoopIndex]).GetTrim(boreUse.TrimIndex).ParameterCurve;
        if (BrepCurveGeometry.ReadExactAffineSpline(oldTrim, oldArc.Interval) is not { } oldBoreUv ||
            !torus.Spline.TryGetCertifiedPieceBounds(torus.ModeledDomain, out var torusBounds) ||
            !straight.TryGetCertifiedPieceBounds(straight.ActiveSurfaceBounds, out var cylinderBounds) ||
            !oldRound.TryGetCertifiedPieceBounds(new(oldDomain.U.Min, oldDomain.V.Min, clipStart, oldDomain.V.Max), out var removedRound))
            return false;

        var boreUv = Bounds2d.Empty;
        foreach (var trim in new[] { oldBoreUv, geometry.OnBore.Second, geometry.Seam.First })
        {
            if (!CertifiedCurveSegments.TryReadProfile(trim, new(trim.DomainStart, trim.DomainEnd), out var nets) || nets.Count == 0)
                return false;
            foreach (var net in nets)
            {
                if (!TryReadBoreLedgeControlBox(net, out var box))
                    return false;
                boreUv = boreUv.Union(box);
            }
        }
        if (!TryLiftBoreLedgeUvBox(new BrepFaceSurface3d(oldBore), boreUv, out var boreBounds))
            return false;

        // The nonplanar changed pieces are covered explicitly. Each edited planar face
        // changes inside the hull of its old and new local contours, including W and H.
        var changed = torusBounds.Union(cylinderBounds).Union(removedRound).Union(boreBounds)
            .Include(first.GetVertex(site.Corner).Point).Include(first.GetVertex(site.FarCorner).Point);
        for (var i = 0; i < first.Faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (id == pass.Round || id == site.Top || id == site.Front || id == site.Bore || id == site.Cliff || id == site.FarCap)
                continue;
            var face = first.GetFace(id);
            if (face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.OffsetDefinition is not null)
                return false;
            var support = new BrepFaceSurface3d(face);
            var changedZone = ((RoundedInterval)first.Tolerance).TightAdd(limit);
            var margin = changedZone.TightAdd(Math.Max(face.Tolerance, first.Tolerance)).High;
            if (support.TryGetCertifiedPieceBounds(support.Domain, out var whole) && Separates(whole, margin))
                continue;
            if (CertifiedFaceTrims.TryCreate(first, face, cancellationToken: token) is not { } trims ||
                !trims.TryBoundFaceDomain(support.Domain, out var uv) ||
                !support.TryGetCertifiedPieceBounds(uv, out var actual) || !Separates(actual, margin))
                return false;
        }
        return true;

        bool Separates(Bounds3d other, double margin) =>
            Gap(changed.Min.X, changed.Max.X, other.Min.X, other.Max.X, margin) ||
            Gap(changed.Min.Y, changed.Max.Y, other.Min.Y, other.Max.Y, margin) ||
            Gap(changed.Min.Z, changed.Max.Z, other.Min.Z, other.Max.Z, margin);

        static bool Gap(double a, double b, double c, double d, double margin)
        {
            var difference = new RoundedInterval(a, b).TightSubtract(new RoundedInterval(c, d));
            return difference.IsFinite && (difference.Low > margin || difference.High < -margin);
        }
    }
}
