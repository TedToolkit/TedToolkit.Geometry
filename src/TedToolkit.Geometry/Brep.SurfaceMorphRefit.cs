// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts deform_brep, refit_curve and refit_surface in SolidCore's deform/brep.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Morphs a whole body while preserving its topology and trim coordinates.</summary>
    /// <param name="map">The prepared surface morph.</param>
    /// <param name="tolerance">The finite positive model-space limit for refitting and reconciling geometry.</param>
    /// <param name="body">The new body on success.</param>
    /// <param name="cancellationToken">Cancels all fit, trim, and solid verification work.</param>
    /// <returns>True when an affine transform or a certified whole-body refit succeeds.</returns>
    /// <remarks>Nonlinear refitting supports a closed single solid with spline charts and line or spline edges.
    /// A rectangular solid can follow a translation along a Cartesian axis while its edges and side faces stay fixed.
    /// A single rectangular planar sheet can follow a full translation or normal-to-normal morph when its complete source chart
    /// coincides with the base rectangle and the matched target chart has a certified one-to-one projection.
    /// A rectangular solid can follow an outward normal morph onto a quadratic graph when the actual fitted boundary
    /// extends to an injective interpolation throughout the source box. Refitting retains topology IDs, mass attributes and
    /// UV trims. The new supports and edges are splines. Procedural face supports and singular trims require another path.</remarks>
    /// <exception cref="ArgumentNullException">The map is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryMorph(SurfaceMorphMap map, double tolerance, [NotNullWhen(true)] out Brep? body,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(map);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (TryMorphAffine(map, out body) || TryMorphRectangularSheet(map, tolerance, cancellationToken, out body) ||
            TryMorphFixedRimShear(map, tolerance, cancellationToken, out body))
            return true;

        var fitLimit = tolerance / 4;
        if (!(fitLimit > 0) || !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            CheckTopology(cancellationToken).Length != 0)
            return false;
        try
        {
            if (map.TryReadNormalGraph(out var graph) && TryReadNormalGraphSolidHull(out var hull) &&
                graph.TryProveInjective(hull, out _, out _) &&
                TryRefitNormalGraphBox(graph, hull, fitLimit, tolerance / 2, cancellationToken) is { } normalBox)
            {
                body = normalBox;
                return true;
            }
            if (!map.TryEncloseJacobian(GetBounds(), out var jacobian) || !ProvesOneToOne(jacobian) ||
                !TryRefitMorphedGeometry(map, fitLimit, tolerance / 2, cancellationToken, out var candidate))
                return false;
            if (!candidate.IsManifoldSolid || candidate.CheckTopology(cancellationToken).Length != 0 ||
                !candidate.TryGetVolumeEnclosureCore(out var volume, signOnly: true, cancellationToken) ||
                volume.Sign != BrepVolumeSign.Positive)
                return false;
            body = candidate;
            return true;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadNormalGraphSolidHull(out Bounds3d hull)
    {
        // The closed material lies in the convex hull of its boundary. Use the represented
        // geometry here so an exact chart-rim contact is not padded beyond the source layer.
        hull = Bounds3d.Empty;
        foreach (var vertex in _vertices)
        {
            if (!vertex.Point.IsFinite)
                return false;
            hull = hull.Include(vertex.Point);
        }
        foreach (var edge in _edges)
        {
            switch (edge.Curve)
            {
                case LineSegment3d segment when segment.Start.IsFinite && segment.End.IsFinite:
                    hull = hull.Include(segment.Start).Include(segment.End);
                    break;
                case BSplineCurve spline when SurfaceMorphMap.TryReadPositiveControlHull(spline.ControlPoints, spline.Weights, out var controls):
                    hull = hull.Union(controls);
                    break;
                default:
                    return false;
            }
        }
        foreach (var face in _faces)
        {
            var chart = face.Surface;
            if (!SurfaceMorphMap.TryReadPositiveControlHull(chart.ControlPoints, chart.Weights, out var controls))
                return false;
            hull = hull.Union(controls);
        }
        return true;
    }

    private bool TryRefitMorphedGeometry(SurfaceMorphMap map, double fitLimit, double gapLimit, CancellationToken token,
        [NotNullWhen(true)] out Brep? body)
    {
        body = null;
        var vertices = (BrepVertex[])_vertices.Clone();
        var edges = (BrepEdge[])_edges.Clone();
        var faces = (BrepFace[])_faces.Clone();
        for (var i = 0; i < vertices.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (!map.TryMapPoint(vertices[i].Point, out var point))
                return false;
            vertices[i] = vertices[i] with { Point = point };
        }

        for (var i = 0; i < edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var edge = edges[i];
            var spline = edge.Curve switch
            {
                BSplineCurve spatial => spatial,
                LineSegment3d segment => segment.ToBSplineCurve(),
                _ => null,
            };
            if (spline is null || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !map.TryRefitCurve(spline, edge.Interval, fitLimit, out var fit, out _, token) ||
                !TryGetMorphedEndpointGap(fit, fit.DomainStart, vertices[start.Index].Point, out var startGap) ||
                !TryGetMorphedEndpointGap(fit, fit.DomainEnd, vertices[end.Index].Point, out var endGap) ||
                !AcceptVertexGap(start, startGap) || !AcceptVertexGap(end, endGap))
                return false;
            edges[i] = edge with { Curve = fit, CurveLabel = null };
        }

        for (var i = 0; i < faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var face = faces[i];
            if (face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.OffsetDefinition is not null || face.ScrewSweepDefinition is not null ||
                !map.TryRefitSurface(face.Surface, face.Surface.ActiveSurfaceBounds, fitLimit, out var fit, out _, token))
                return false;
            faces[i] = new BrepFace(fit, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute,
                face.ModeledDomain).WithTolerance(face.Tolerance);
        }

        var candidate = new Brep(vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        for (var i = 0; i < faces.Length; i++)
        foreach (var loopId in faces[i].Loops)
        {
            var loop = candidate.GetLoop(loopId);
            for (var trim = 0; trim < loop.TrimCount; trim++)
            {
                token.ThrowIfCancellationRequested();
                var use = loop.GetTrim(trim);
                if (use.Edge is not { } id)
                    return false;
                var edge = edges[id.Index];
                var start = edge.StartVertex!.Value;
                var end = edge.EndVertex!.Value;
                if (!candidate.TryBoundEdgeTrimImageGap(new(i), loopId, trim, out var gap, resolution: fitLimit,
                        sufficientBound: gapLimit, cancellationToken: token) || !(gap <= gapLimit) ||
                    !TryGetMorphedCornerGap(use.ParameterCurve, faces[i].Surface, atEnd: false, vertices[start.Index].Point, out var startGap) ||
                    !TryGetMorphedCornerGap(use.ParameterCurve, faces[i].Surface, atEnd: true, vertices[end.Index].Point, out var endGap) ||
                    !AcceptVertexGap(start, startGap) || !AcceptVertexGap(end, endGap))
                    return false;
                edges[id.Index] = edge with { Tolerance = Math.Max(edge.Tolerance, 2 * gap) };
            }
        }
        body = candidate;
        return true;

        bool AcceptVertexGap(BrepVertexId vertex, double gap)
        {
            if (!(gap <= gapLimit))
                return false;
            vertices[vertex.Index] = vertices[vertex.Index] with
            {
                Tolerance = Math.Max(vertices[vertex.Index].Tolerance, 2 * gap),
            };
            return true;
        }
    }

    private static bool TryGetMorphedEndpointGap(BSplineCurve curve, double parameter, Point3d point, out double gap)
    {
        gap = default;
        if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, parameter, 0, out var bounds))
            return false;
        gap = (bounds.Position - new RoundedVector3d(point)).ScaledLength().High;
        return double.IsFinite(gap);
    }

    private static bool TryGetMorphedCornerGap(ICurve3d trim, BSplineSurface surface, bool atEnd, Point3d vertex, out double gap)
    {
        gap = default;
        var parameter = atEnd ? trim.DomainEnd : trim.DomainStart;
        var side = atEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
        while (trim is BoundedUvCurve bounded)
            trim = bounded.Source;
        var guide = trim switch
        {
            LineSegment3d line => line.ToBSplineCurve(),
            BSplineCurve2d planar => (ICurve3d)planar.EmbeddedCurve,
            HomogeneousBSplineCurve2d planar => planar.EmbeddedCurve,
            _ => trim,
        };
        if (!SurfaceCertification.TryReadGapCurveJet(guide, parameter, 0, side, out var uv) ||
            !SurfaceCertification.TryEncloseChartJet(surface, uv.Position.X, uv.Position.Y,
                SurfaceCertification.ChartJet.Point, out var lifted))
            return false;
        gap = (lifted - new RoundedVector3d(vertex)).ScaledLength().High;
        return double.IsFinite(gap);
    }

    private static bool ProvesOneToOne(SurfaceMorphJacobianBounds jacobian)
    {
        // A uniform bound below one for the derivative of (morph - identity) rules out equal images.
        var x = UpperColumnChange(jacobian.AlongX, new(1, 0, 0));
        var y = UpperColumnChange(jacobian.AlongY, new(0, 1, 0));
        var z = UpperColumnChange(jacobian.AlongZ, new(0, 0, 1));
        return (x + y + z).High < 1;

        static Interval UpperColumnChange(Bounds3d bounds, Vector3d axis)
        {
            var (min, max) = (bounds.Min, bounds.Max);
            var change = new RoundedVector3d(new(min.X, max.X), new(min.Y, max.Y), new(min.Z, max.Z)) -
                new RoundedVector3d(axis);
            return change.LengthSquared();
        }
    }
}
