// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/hcr.rs::compute_silhouettes and its paired surface trim installation.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryPrepareSweepSilhouettes(Vector3d direction, out Brep scene, out BrepEdgeId[] outline,
        CancellationToken cancellationToken) =>
        TryPrepareSweepSilhouettesCore(direction, out scene, out outline, cancellationToken);

    private bool TryPrepareSweepSilhouettesCore(Vector3d direction, out Brep scene, out BrepEdgeId[] outline,
        CancellationToken cancellationToken, bool orderNativeBoundaries = false)
    {
        scene = this;
        outline = [];
        var orderedBoundaries = false;
        var discovered = new HashSet<BrepEdgeId>();
        var zone = Math.Clamp(Tolerance, 1e-9, .001);
        var view = PlaneProjection3d.Parallel(default, direction);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = scene.GetFace(id);
            if (face.Plane is not null || face.Surface.IsPlanar())
                continue;

            var cuts = new List<FaceCutGuide>();
            var analytic = scene.TryReadAnalyticSweepSilhouettes(id, direction, zone, cuts, cancellationToken);
            if (analytic && face.SurfaceLabel is CylinderFaceLabel cylinder &&
                cylinder.Frame.ZAxis.Cross(direction).Length <= 1e-12)
            {
                scene = scene.SplitGrazingCylinderSeam(id, zone, cancellationToken);
                continue;
            }
            if (!analytic)
            {
                if (!scene.TryGetFaceSilhouetteCurves(id, view, zone, Math.PI / 36, out var contours, cancellationToken))
                    return false;
                foreach (var contour in contours)
                {
                    var spatial = (BSplineCurve)contour.Curve;
                    var uv = ((BSplineCurve2d)contour.Parameters).EmbeddedCurve.ToFiniteCartesianSpline();
                    cuts.Add(new(spatial, new(face.Surface, uv)));
                }
            }

            for (var cut = cuts.Count - 1; cut >= 0; cut--)
            {
                var intervals = scene.ClassifyFaceCurve(id, cuts[cut].Trace, zone, cancellationToken).Intervals;
                var interior = false;
                foreach (var part in intervals)
                    interior |= part.Midpoint.Classification.Location == BrepFacePointLocation.Interior;
                if (!interior)
                    cuts.RemoveAt(cut);
            }
            if (cuts.Count == 0)
                continue;
            if (orderNativeBoundaries &&
                scene.TryPrepareNativeCurvedSweepBoundarySites(id, cuts, zone, cancellationToken) is { } prepared)
            {
                scene = prepared;
                orderedBoundaries = true;
            }
            var firstNewEdge = scene._edges.Length;
            if (scene.SplitFaceByTraces(id, cuts, zone, cancellationToken, nativeSweepGuideOrder: orderedBoundaries)
                is not { } split)
                return false;
            scene = split.Body;
            var fragments = split.Regions.Select(region => region.Face).ToHashSet();
            for (var edge = firstNewEdge; edge < scene._edges.Length; edge++)
            {
                var uses = scene.GetRadialEdgeUses(new(edge));
                if (uses.Length == 2 && uses[0].Face != uses[1].Face &&
                    fragments.Contains(uses[0].Face) && fragments.Contains(uses[1].Face))
                    discovered.Add(new(edge));
            }
        }
        var qualifying = scene.GetSweepSilhouetteEdges(direction, cancellationToken).Concat(discovered).Distinct();
        // HCR classifies the edited scene in edge-list order and exposes its outline newest first.
        outline = orderedBoundaries
            ? [.. qualifying.OrderByDescending(edge => edge.Index)]
            : [.. qualifying.OrderBy(edge => edge.Index)];
        return true;
    }

    private bool TryReadAnalyticSweepSilhouettes(BrepFaceId id, Vector3d direction, double zone, List<FaceCutGuide> cuts,
        CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var surface = face.Surface;
        Frame3d form;
        PlanarSurface3d plane;
        switch (face.SurfaceLabel)
        {
            case SphereFaceLabel sphere:
                form = sphere.Frame;
                var axis = form.ZAxis;
                if (axis.Cross(direction).Length <= 1e-12)
                {
                    var v = surface.ActiveSurfaceBounds.V.Midpoint;
                    var equator = surface.CreateIsoCurveAtV(v);
                    var deviation = equator.ControlPoints.ToArray().Max(p => Math.Abs(p.OffsetFrom(form.Origin).Dot(axis)));
                    if (deviation <= zone / 8)
                    {
                        cuts.Add(ReadSweepIsocurve(surface, equator, v, atU: false));
                        return true;
                    }
                }
                else if (Math.Abs(axis.Dot(direction)) <= 1e-12 &&
                    TryReadSphereMeridianSweepSilhouettes(surface, form.Origin, direction, zone, cuts))
                    return true;
                var x = Math.Abs(form.XAxis.Dot(direction)) < .9 ? form.XAxis : form.YAxis;
                if (!Frame3d.TryCreateFromStep(form.Origin, direction, x, out var view))
                    return false;
                plane = new(view.Origin, view.XAxis, view.YAxis);
                break;
            case CylinderFaceLabel cylinder:
                return TryReadCylinderSweepSilhouettes(surface, cylinder.Frame, direction, zone, cuts);
            default:
                return false;
        }

        var reach = zone + surface.ControlPoints.ToArray().Max(point => point.OffsetFrom(form.Origin).Length);
        var bounds = new Bounds2d(-reach, -reach, reach, reach);
        var sections = IntersectFaceSurface(id, plane, bounds, zone, cancellationToken);
        foreach (var section in sections.Sections)
        {
            if (section.Kind != SplineSectionKind.Crossing)
                continue;
            var range = new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd);
            var spatial = BrepCurveGeometry.ToBoundedSpline(section.Curve, range, zone);
            cuts.Add(new(spatial, new(surface, section.FaceParameters)));
        }
        return true;
    }

    private static bool TryReadCylinderSweepSilhouettes(BSplineSurface surface, Frame3d cylinder, Vector3d direction,
        double zone, List<FaceCutGuide> cuts)
    {
        if (surface.DegreeV != 1 || surface.ControlPointCountV != 2)
            return false;
        var domain = surface.ActiveSurfaceBounds;
        var lower = surface.CreateIsoCurveAtV(domain.V.Min);
        var upper = surface.CreateIsoCurveAtV(domain.V.Max);
        if (!lower.Weights.SequenceEqual(upper.Weights))
            return false;
        var axis = cylinder.ZAxis;
        for (var i = 0; i < lower.ControlPoints.Length; i++)
        {
            var ruling = upper.ControlPoints[i].OffsetFrom(lower.ControlPoints[i]);
            if (!ruling.TryNormalizeDirection(out var unit) || unit.Cross(axis).Length > 1e-12)
                return false;
        }
        var across = axis.Cross(direction);
        if (across.Length <= 1e-12)
            return true;
        var plane = new Plane3d(cylinder.Origin, across.Cross(axis));
        foreach (var hit in lower.IntersectPlane(plane, domain.U, coplanarTolerance: zone / 128))
        {
            if (hit.IsRange)
                return false;
            var u = hit.Parameters.Min;
            var outline = surface.CreateIsoCurveAtU(u);
            cuts.Add(ReadSweepIsocurve(surface, outline, u, atU: true));
        }
        return true;
    }

    private static bool TryReadSphereMeridianSweepSilhouettes(BSplineSurface surface, Point3d center, Vector3d direction,
        double zone, List<FaceCutGuide> cuts)
    {
        var domain = surface.ActiveSurfaceBounds;
        var ring = surface.CreateIsoCurveAtV(domain.V.Midpoint);
        var pending = new List<FaceCutGuide>();
        foreach (var hit in ring.IntersectPlane(new(center, direction), domain.U, coplanarTolerance: zone / 128))
        {
            if (hit.IsRange)
                return false;
            var u = hit.Parameters.Min;
            var meridian = surface.CreateIsoCurveAtU(u);
            foreach (var point in meridian.ControlPoints)
                if (Math.Abs(point.OffsetFrom(center).Dot(direction)) > zone / 8)
                    return false;
            pending.Add(ReadSweepIsocurve(surface, meridian, u, atU: true));
        }
        if (pending.Count == 0)
            return false;
        cuts.AddRange(pending);
        return true;
    }

    private static FaceCutGuide ReadSweepIsocurve(BSplineSurface surface, BSplineCurve curve, double coordinate, bool atU)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var a = atU ? new Point3d(coordinate, range.Min, 0) : new(range.Min, coordinate, 0);
        var b = atU ? new Point3d(coordinate, range.Max, 0) : new(range.Max, coordinate, 0);
        var uv = new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(range);
        return new(curve, new(surface, uv));
    }

    private Brep SplitGrazingCylinderSeam(BrepFaceId face, double zone, CancellationToken cancellationToken)
    {
        var support = GetFace(face);
        var domain = new FaceUvRegion(this, support).Domain;
        var site = support.Surface.Evaluate(domain.U.Min, domain.V.Midpoint);
        // In the axial view, merging the grazing cylinder's silhouette into its chart splits the seam
        // at mid-height. Both resulting seam uses still belong to the same face.
        foreach (var id in GetFaceEdgeIds(face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face != face || uses[1].Face != face)
                continue;
            var edge = GetEdge(id);
            var hit = edge.Curve.DropPoint(site, new(InitialParameter: edge.Interval.Midpoint), edge.Interval).Solution;
            if (hit is not { } contact || contact.Distance > zone ||
                !edge.Interval.Contains(contact.Parameters.Min) ||
                contact.Parameters.Min == edge.Interval.Min || contact.Parameters.Min == edge.Interval.Max ||
                site.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min)).Length <= zone ||
                site.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)).Length <= zone)
                continue;
            var parameter = contact.Parameters.Min;
            var added = new BrepVertex(edge.Curve.Evaluate(parameter)) { Tolerance = edge.Tolerance };
            var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>
            {
                [id] = [(parameter, new(_vertices.Length))]
            };
            return ApplyBoundarySplits([.. _vertices, added], cuts, cancellationToken,
                preserveMatchedTrimParameters: true, trimContactTolerance: zone).Body;
        }
        return this;
    }
}
