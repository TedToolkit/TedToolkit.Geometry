// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boundary projection in SolidCore's blend/foot_blend.rs::strip_face. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Trims a weld support to the strip between the root, toe and two transverse cuts.</summary>
    /// <param name="support">An affine plane, cylinder or tensor-product spline support.</param>
    /// <param name="root">The boundary along the joint, directed from the start cut to the end cut.</param>
    /// <param name="toe">The boundary along the toe, directed from the start cut to the end cut.</param>
    /// <param name="startCut">The start section from the root to the toe, or null at a collapsed tip.</param>
    /// <param name="endCut">The end section from the root to the toe, or null at a collapsed tip.</param>
    /// <param name="tolerance">The positive model-space join and lift tolerance.</param>
    /// <param name="strip">The single trimmed support face on success.</param>
    /// <returns>True when the four curves form a connected, consistently oriented loop on the support.</returns>
    public static bool TryCreateWeldSupportStrip(ISurface3d support, BSplineCurve root, BSplineCurve toe, BSplineCurve? startCut,
        BSplineCurve? endCut, double tolerance, [NotNullWhen(true)] out Brep? strip)
    {
        ArgumentNullException.ThrowIfNull(root);
        ArgumentNullException.ThrowIfNull(toe);
        var edges = new List<SurfaceBoundaryEdge>(4) { WeldTrimUse(root) };
        if (endCut is not null)
            edges.Add(WeldTrimUse(endCut));
        edges.Add(WeldTrimUse(toe, true));
        if (startCut is not null)
            edges.Add(WeldTrimUse(startCut, true));
        return TryCreateTrimmedWeldSheet(support, [.. edges], tolerance, out strip);
    }

    /// <summary>Creates a planar cap bounded by the three curves of a transverse weld cut.</summary>
    /// <param name="cut">The section and its two support curves.</param>
    /// <param name="tolerance">The positive model-space join and lift tolerance.</param>
    /// <param name="cap">The planar cap on success.</param>
    /// <param name="reverseNormal">True for a cap whose normal points opposite to the joint tangent.</param>
    /// <returns>True when the cut curves enclose an oriented planar face.</returns>
    public static bool TryCreateWeldCutCap(WeldBeadTransverseCut cut, double tolerance, [NotNullWhen(true)] out Brep? cap,
        bool reverseNormal = false)
    {
        ArgumentNullException.ThrowIfNull(cut);
        cap = null;
        if (!cut.Station.Tangent.TryUnitize(out var normal) || !cut.Station.Root.IsFinite)
            return false;
        var axes = Frame3d.FromPlane(reverseNormal ? normal.Scale(-1) : normal, 0);
        var plane = new PlanarSurface3d(cut.Station.Root, axes.XAxis, axes.YAxis);
        return TryCreateTrimmedWeldSheet(plane,
            [WeldTrimUse(cut.FirstSupportCurve), WeldTrimUse(cut.Section), WeldTrimUse(cut.SecondSupportCurve, true)],
            tolerance, out cap);
    }

    private static SurfaceBoundaryEdge WeldTrimUse(BSplineCurve curve, bool reversed = false) =>
        new(curve, new(curve.DomainStart, curve.DomainEnd), reversed);

    private static bool TryCreateTrimmedWeldSheet(ISurface3d support, SurfaceBoundaryEdge[] edges, double tolerance,
        [NotNullWhen(true)] out Brep? strip)
    {
        strip = null;
        if (support is not (PlanarSurface3d or CylinderSurface3d or BSplineSurface) ||
            !(tolerance > 0 && tolerance <= 1000))
            return false;
        var corners = new Point3d[edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var previous = edges[(i + edges.Length - 1) % edges.Length];
            corners[i] = edge.Curve.Evaluate(edge.IsReversed ? edge.Interval.Max : edge.Interval.Min);
            var precedingEnd = previous.Curve.Evaluate(previous.IsReversed ? previous.Interval.Min : previous.Interval.Max);
            if (!(corners[i].OffsetFrom(precedingEnd).Length <= tolerance))
                return false;
        }
        try
        {
            if (!TryPrepareWeldSupportTrim(support, edges, tolerance, out var form, out var label, out var trims))
                return false;
            var sheet = MakeSheet(form, label, trims, reverse: false);
            var winding = sheet.GetFaceLoopUvOrientation(new(0), new(0));
            if (winding == BrepLoopOrientation.Undetermined)
                return false;
            strip = winding == BrepLoopOrientation.Counterclockwise ? sheet : MakeSheet(form, label, trims, reverse: true);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
        {
            return false;
        }

        Brep MakeSheet(BSplineSurface form, IBrepFaceLabel? label, ICurve3d[] trims, bool reverse)
        {
            var boundary = new SolidBoundary(tolerance);
            var vertices = Array.ConvertAll(corners, point => boundary.AddVertex(point));
            var loop = new BrepEdgeUse[edges.Length];
            for (var i = 0; i < edges.Length; i++)
            {
                var edge = edges[i];
                var from = vertices[i];
                var to = vertices[(i + 1) % vertices.Length];
                var id = boundary.AddEdge(edge.Curve, edge.Interval, edge.IsReversed ? to : from, edge.IsReversed ? from : to);
                loop[i] = new(id, edge.IsReversed, trims[i]);
            }
            if (reverse)
                ReverseLoop(loop);
            if (support is PlanarSurface3d plane)
                boundary.AddPlanarFace(plane, form.ActiveSurfaceBounds, [loop]);
            else
                boundary.AddLabeledFace(form, label, loop);
            return boundary.Build(closed: false);
        }
    }

    private static bool TryPrepareWeldSupportTrim(ISurface3d support, SurfaceBoundaryEdge[] edges, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? form, out IBrepFaceLabel? label, [NotNullWhen(true)] out ICurve3d[]? trims)
    {
        form = null;
        label = null;
        trims = null;
        if (support is BSplineSurface spline)
        {
            form = spline;
        }
        else
        {
            if (!SurfaceBoundaryExtent.TryMeasure(support, [edges], tolerance, out var extent))
                return false;
            if (support is PlanarSurface3d plane)
                form = plane.CreatePatch(extent);
            else if (support is CylinderSurface3d cylinder)
            {
                label = new CylinderFaceLabel(cylinder.Frame, cylinder.Radius);
                form = SurfaceSplineForm.CreateOnOwnArcs(label, extent, tolerance).Spline;
            }
        }
        if (form is null || !SurfaceParameterCurves.TryRecoverFittedLoop(form,
                Array.ConvertAll(edges, edge => new SurfaceParameterEdgeUse(edge)), out var uv, tolerance, form.ActiveSurfaceBounds))
            return false;
        var converted = new ICurve3d[uv.Length];
        for (var i = 0; i < converted.Length; i++)
        {
            if (uv[i] is not ICurve3d curve)
                return false;
            converted[i] = curve;
        }
        trims = converted;
        return true;
    }
}
