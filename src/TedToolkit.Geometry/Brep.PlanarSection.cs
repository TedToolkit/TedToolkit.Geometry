// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/planar_section.rs and intersect/api_intersectors.rs::intersect_brep_with_plane.

namespace TedToolkit.Geometry;

/// <summary>Represents a section curve, its source face, and its trace on that face.</summary>
/// <param name="Face">The contributing face ID in the input snapshot.</param>
/// <param name="Curve">The bounded model-space section curve.</param>
/// <param name="FaceParameters">The source face UV trace stored in XY on the same parameter interval.</param>
/// <param name="Kind">The geometric relationship of the two supports along the section.</param>
public sealed record BrepPlaneSection(BrepFaceId Face, ICurve3d Curve, BSplineCurve FaceParameters, SplineSectionKind Kind);

public sealed partial class Brep
{
    /// <summary>Returns the trimmed curves formed by intersecting this body with an infinite plane.</summary>
    /// <param name="plane">A plane with a finite origin and nonzero finite normal. The normal is normalized internally.</param>
    /// <param name="tolerance">The positive model-space intersection and coincidence tolerance. Defaults to the body tolerance.</param>
    /// <param name="cancellationToken">Cancels face traversal and trim classification.</param>
    /// <returns>The section curves and their face UV traces in the order of their contributing faces.</returns>
    /// <remarks>A curve covered by an earlier curve retains that earlier face as its source. Coplanar faces can
    /// contribute through their transverse neighbors. Isolated point contacts belong to the per-face intersection query.</remarks>
    /// <exception cref="ArgumentException">The plane origin or normal is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A face support or trace cannot be intersected.</exception>
    /// <exception cref="ArithmeticException">The projected body bounds or a section cannot be represented at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepPlaneSection[] IntersectPlane(Plane3d plane, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        if (!plane.Origin.IsFinite || !plane.Normal.TryNormalizeDirection(out var normal))
            throw new ArgumentException("The section plane requires a finite origin and a nonzero finite normal.", nameof(plane));
        if (tolerance is { } requested && (!(requested > 0) || !double.IsFinite(requested)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (_faces.Length == 0)
            return [];

        var zone = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        var frame = Frame3d.FromPlane(normal, 0);
        var tool = new PlanarSurface3d(plane.Origin, frame.XAxis, frame.YAxis);
        var box = GetBounds(modelTolerance: zone);
        var domain = Bounds2d.Empty;
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        for (var i = 0; i < 8; i++)
        {
            Point3d corner = new((i & 1) == 0 ? box.Min.X : box.Max.X, (i & 2) == 0 ? box.Min.Y : box.Max.Y,
                (i & 4) == 0 ? box.Min.Z : box.Max.Z);
            var height = corner.OffsetFrom(plane.Origin).Dot(normal);
            if (!double.IsFinite(height))
                throw new ArithmeticException("The signed section bounds exceed double precision.");
            low = Math.Min(low, height);
            high = Math.Max(high, height);
            domain = domain.Include(tool.GetParameters(corner));
        }
        if (low > zone || high < -zone)
            return [];
        var pad = Math.Max(zone, 64 * (double.BitIncrement(1d) - 1) * domain.MaximumMagnitude);
        domain = new(domain.Min.X - pad, domain.Min.Y - pad, domain.Max.X + pad, domain.Max.Y + pad);
        if (!(domain.IsBounded && domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArithmeticException("The projected section bounds exceed double precision.");

        var selected = new List<(BrepPlaneSection Section, BSplineCurve Guide, Bounds3d Bounds)>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = _faces[i];
            var support = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
            if (support is not null && support.Normal.Cross(normal).Length <= 32 * (double.BitIncrement(1d) - 1))
                continue;
            var hit = IntersectFaceSurface(id, tool, domain, zone, cancellationToken);
            foreach (var section in hit.Sections)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (section.Kind == SplineSectionKind.CoincidentBoundary)
                    continue;
                var range = new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd);
                var guide = BrepCurveGeometry.ToBoundedSpline(section.Curve, range, zone);
                var bounds = Bounds3d.Empty;
                foreach (var point in guide.ControlPoints)
                    bounds = bounds.Include(point);
                if (support is not null && IsEmbeddedSection(id, section, guide, range) ||
                    selected.Any(item => BoundsOverlap(bounds, item.Bounds) && Coincides(guide, range, item.Guide)))
                    continue;
                selected.Add((new(id, section.Curve, section.FaceParameters, section.Kind), guide, bounds));
            }
        }
        return selected.Select(item => item.Section).ToArray();

        bool BoundsOverlap(Bounds3d first, Bounds3d second) => first.Min.X <= second.Max.X + zone && second.Min.X <= first.Max.X + zone &&
            first.Min.Y <= second.Max.Y + zone && second.Min.Y <= first.Max.Y + zone && first.Min.Z <= second.Max.Z + zone && second.Min.Z <= first.Max.Z + zone;

        bool IsEmbeddedSection(BrepFaceId face, BrepFaceSurfaceSection section, BSplineCurve guide, ParameterInterval range)
        {
            var point = section.FaceParameters.Evaluate(range.Midpoint);
            if (ClassifyFaceUv(face, new(point.X, point.Y), zone).Edge is not { } id)
                return false;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length < 2)
                return false;
            foreach (var use in uses)
                if (use.Face != face)
                    return false;
            return Coincides(guide, range, BrepCurveGeometry.ToBoundedSpline(GetEdge(id), zone));
        }

        bool Coincides(BSplineCurve first, ParameterInterval range, BSplineCurve second)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var other = new ParameterInterval(second.DomainStart, second.DomainEnd);
            if (first.FitsAlignedCurve(second, zone) || first.FitsAlignedCurve(second.Reverse(), zone))
                return true;
            var resolution = 64 * (double.BitIncrement(1d) - 1) * Math.Max(range.Length, range.MaximumMagnitude);
            return first.FindCoincidentSpans(second, range, other, zone).Any(overlap =>
                overlap.FirstParameters.Min - range.Min <= resolution && range.Max - overlap.FirstParameters.Max <= resolution);
        }
    }
}
