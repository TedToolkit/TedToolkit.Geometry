// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/procedural_sweep/record.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BrepSweepSurface3d
{
    internal ScrewSweepNurbsForm3d? ScrewDefinition => _definition as ScrewSweepNurbsForm3d;

    internal bool CertifyAuthoredFormWithinBound { get; }

    internal (ChartAxis U, ChartAxis V, bool Swapped, Transform3d Placement) ScrewDefinitionChart => (_u, _v, _swapped, _placement);

    internal static bool TryAdoptScrewDefinition(ScrewSweepNurbsForm3d definition, BSplineSurface net,
        ChartAxis u, ChartAxis v, bool swapped, Transform3d placement, double claimedBound,
        [NotNullWhen(true)] out BrepSweepSurface3d? sweep, bool certifyAuthoredFormWithinBound = false)
    {
        sweep = null;
        if (!double.IsFinite(u.Scale) || u.Scale == 0 || !double.IsFinite(v.Scale) || v.Scale == 0 ||
            placement != placement.WithAffineExtension() || !placement.TryGetSimilarityScale(out _) || !PreservesOrientation(placement))
            return false;

        var chart = net.ActiveSurfaceBounds;
        var fromU = u.Map(chart.U.Min);
        var toU = u.Map(chart.U.Max);
        var fromV = v.Map(chart.V.Min);
        var toV = v.Map(chart.V.Max);
        var subdomain = new Bounds2d(Math.Min(fromU, toU), Math.Min(fromV, toV), Math.Max(fromU, toU), Math.Max(fromV, toV));
        var canonical = swapped ? definition.NurbsForm.SwapUV() : definition.NurbsForm;
        if (!subdomain.Min.IsFinite || !subdomain.Max.IsFinite || !(subdomain.Width > 0 && subdomain.Height > 0) ||
            !canonical.ActiveSurfaceBounds.Contains(subdomain.Min) || !canonical.ActiveSurfaceBounds.Contains(subdomain.Max))
            return false;

        var expected = subdomain == canonical.ActiveSurfaceBounds ? canonical : canonical.Extract(subdomain);
        if (fromU > toU)
            expected = expected.ReverseU();
        if (fromV > toV)
            expected = expected.ReverseV();
        if (expected.ActiveSurfaceBounds != chart)
            expected = expected.Reparameterize(chart);

        var referenceSize = ControlSize(definition.NurbsForm) + definition.FormDeviationBound;
        var validated = new BrepSweepSurface3d(definition, expected, definition.FormDeviationBound, referenceSize, u, v, swapped,
            Transform3d.Identity);
        if (placement != Transform3d.Identity)
        {
            expected = expected.Transform(placement);
            if (validated.Follow(expected, placement, reversesOrientation: false) is not { } placed)
                return false;
            validated = placed;
        }

        // Compare corresponding chart positions so an otherwise equivalent swapped or reversed wall cannot take this definition.
        var roundoff = ((RoundedInterval)Math.Max(ControlSize(net), ControlSize(expected)) * CertifiedGeometry.Gamma(2048)).High;
        var bound = Math.Max(claimedBound, ((RoundedInterval)validated.FormDeviationBound + roundoff).High);
        if (!double.IsFinite(bound))
            return false;
        var usedAuthoredFormBound = false;
        if (!net.CertifyCorrespondingForm(expected, roundoff))
        {
            // Rounding the inverse map can cross an entire span between adjacent source knots.
            if (!certifyAuthoredFormWithinBound || !u.IsIdentity || !v.IsIdentity)
                return false;
            // Reserve the certified screw approximation and chart roundoff before bounding the authored net.
            var budget = ((RoundedInterval)claimedBound).TightSubtract(validated.FormDeviationBound).TightSubtract(roundoff).Low;
            if (!(budget > 0) || !CertifySharedControlDisplacements(net, expected, budget))
                return false;
            bound = claimedBound;
            usedAuthoredFormBound = true;
        }
        sweep = new(definition, net, bound, referenceSize, u, v, swapped, placement, usedAuthoredFormBound);
        return true;
    }

    private static bool CertifySharedControlDisplacements(BSplineSurface authored, BSplineSurface expected, double budget)
    {
        if (authored.DegreeU != expected.DegreeU || authored.DegreeV != expected.DegreeV ||
            !authored.KnotsU.SequenceEqual(expected.KnotsU) || !authored.KnotsV.SequenceEqual(expected.KnotsV) ||
            !authored.Weights.SequenceEqual(expected.Weights))
            return false;

        // The common positive rational basis forms a convex combination of the corresponding control displacements.
        var limit = ((RoundedInterval)budget).Square().Low;
        var actual = authored.ControlPoints;
        var reference = expected.ControlPoints;
        for (var i = 0; i < actual.Length; i++)
        {
            var a = actual[i];
            var b = reference[i];
            var x = ((RoundedInterval)a.X).TightSubtract(b.X);
            var y = ((RoundedInterval)a.Y).TightSubtract(b.Y);
            var z = ((RoundedInterval)a.Z).TightSubtract(b.Z);
            if (!(x.Square().TightAdd(y.Square()).TightAdd(z.Square()).High <= limit))
                return false;
        }
        return true;
    }

    private static bool PreservesOrientation(Transform3d placement)
    {
        var x = ScaledVector3d.From(placement.XAxis);
        var y = ScaledVector3d.From(placement.YAxis);
        var z = ScaledVector3d.From(placement.ZAxis);
        return x.Dot(y.Cross(z)).Significand > 0;
    }
}
