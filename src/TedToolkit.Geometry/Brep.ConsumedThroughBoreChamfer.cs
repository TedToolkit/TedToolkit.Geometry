// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the closed circular chamfer construction for a bore whose wall is consumed at the far rim.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryChamferConsumedThroughBore(BrepChamferPreparation prepared, double tolerance, out BrepFaceId chamferFace)
    {
        chamferFace = default;
        if (prepared.Definition is not SetbackChamfer { FirstDistance: var depth, SecondDistance: var other } definition ||
            depth != other || !(tolerance > 0 && depth > tolerance) ||
            _faces.Length != 7 || _loops.Length != 9 || _edges.Length != 15 || _vertices.Length != 10 ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return null;
        try
        {
            var edge = prepared.Edge;
            var selected = GetEdge(edge);
            if (selected is not { StartVertex: { } vertex, CurveLabel: Circle3d circle, MassAttribute: null } ||
                selected.EndVertex != vertex || GetVertex(vertex).MassAttribute is not null ||
                GetRadialEdgeUses(edge) is not [var a, var b] || a.Face == b.Face)
                return null;
            var bore = GetFace(a.Face).SurfaceLabel is CylinderFaceLabel ? a.Face : b.Face;
            var capUse = bore == a.Face ? b : a;
            var cylinder = GetFace(bore);
            var cap = GetFace(capUse.Face);
            var capFirst = prepared.FirstSupport == capUse.Face;
            if ((!capFirst && prepared.FirstSupport != bore) || prepared.SecondSupport != (capFirst ? bore : capUse.Face) ||
                cylinder is not { SurfaceLabel: CylinderFaceLabel label, MassAttribute: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null } ||
                cap is not { Plane: { } plane, Loops: [_, var opening] } || capUse.LoopIndex != 1 ||
                GetLoop(opening) is not { TrimCount: 1 } inner ||
                inner.GetTrim(0) is not { Edge: { } rim } trim || rim != edge ||
                !AffineSurfaceChart.TryCreate(cap.Surface, out var chart) ||
                ReadPeriodicBand(cylinder, edge) is not { Swapped: false, ContactRow: 1 } band)
                return null;
            var domain = band.Surface.ActiveSurfaceBounds;
            var reach = Math.Min(1e-9, tolerance / 8);
            var widenedRadius = circle.Radius + depth;
            if (depth != domain.V.Length || circle.Radius != label.Radius ||
                Math.Abs(prepared.FirstNormalOffset - depth) > reach || Math.Abs(prepared.SecondNormalOffset - depth) > reach ||
                !CheckConsumedBoreCylinder(band.Surface, label, domain, reach) ||
                !HasConsumedBoreClearance(bore, capUse.Face, band.FarRim.Edge, widenedRadius, reach, default) ||
                !CheckBrep(BrepValidationLevel.Full).IsValid)
                return null;
            var opposite = GetEdge(band.FarRim.Edge);
            var oldSeam = GetEdge(band.Seam);
            if (opposite.StartVertex is not { } farVertex || opposite.EndVertex != farVertex ||
                oldSeam.MassAttribute is not null ||
                (oldSeam.StartVertex, oldSeam.EndVertex) != (farVertex, vertex) &&
                (oldSeam.StartVertex, oldSeam.EndVertex) != (vertex, farVertex))
                return null;

            var floor = label.Frame.Translate(label.Frame.ZAxis.Scale(domain.V.Min));
            var farRail = band.Surface.CreateIsoCurveAtV(domain.V.Min);
            var cone = new ConeFaceLabel(floor, label.Radius, Math.PI / 4);
            var surface = BuildConsumedBoreChamfer(farRail, floor, label.Radius, depth);
            var topRail = surface.CreateIsoCurveAtV(depth);
            if (!surface.LiesOnAnalyticSupport(new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)) ||
                BuildConsumedBoreOpening(selected, circle, widenedRadius, topRail, band.ContactRim.Increases, chart, trim)
                    is not { } top)
                return null;

            var seam = surface.CreateIsoCurveAtU(domain.U.Min);
            if (oldSeam.StartVertex == vertex)
                seam = seam.Reverse();
            var vertices = _vertices.ToArray();
            var edges = _edges.ToArray();
            var loops = _loops.ToArray();
            var faces = _faces.ToArray();
            vertices[vertex.Index] = vertices[vertex.Index] with { Point = top.Start };
            edges[edge.Index] = top.Edge;
            edges[band.Seam.Index] = oldSeam with { Curve = seam.Reparameterize(oldSeam.Interval), CurveLabel = null };
            loops[opening.Index] = new([top.Trim], vertex: null);
            var wallLoop = cylinder.Loops[0];
            var source = GetLoop(wallLoop);
            var chamferTrims = new BrepTrim[source.TrimCount];
            for (var i = 0; i < chamferTrims.Length; i++)
            {
                var original = source.GetTrim(i);
                var clock = GetEdge(original.Edge!.Value).Interval;
                var from = original.ParameterCurve.Evaluate(clock.Min);
                var to = original.ParameterCurve.Evaluate(clock.Max, SplineKnotSide.Left);
                chamferTrims[i] = original with
                {
                    ParameterCurve = BrepPrimitives.RingIsoTrim(ChamferUv(from), ChamferUv(to), clock),
                };
            }
            loops[wallLoop.Index] = new(chamferTrims, vertex: null);
            var chamfer = new BrepFace(surface, [wallLoop], cylinder.FirstSideIsReversed, modeledDomain: surface.ActiveSurfaceBounds,
                surfaceLabel: cone).WithTolerance(cylinder.Tolerance);
            faces[bore.Index] = AttachConsumedBoreChamferDefinition(chamfer, band, cylinder, plane, chart, topRail, definition,
                capFirst, tolerance);
            var result = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
                !result.CheckBrep(BrepValidationLevel.Full).IsValid ||
                !result.TryBoundEdgeTrimGap(edge, tolerance, out _) ||
                !result.TryBoundEdgeTrimGap(band.FarRim.Edge, tolerance, out _) ||
                !result.TryBoundEdgeTrimGap(band.Seam, tolerance, out _))
                return null;
            chamferFace = bore;
            return result;

            Point3d ChamferUv(Point3d old) => new(old.X <= domain.U.Midpoint ? domain.U.Min : domain.U.Max,
                old.Y <= domain.V.Midpoint ? 0 : depth, 0);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static BSplineSurface BuildConsumedBoreChamfer(BSplineCurve far, Frame3d floor, double boreRadius, double depth)
    {
        var controls = new Point3d[2 * far.ControlPoints.Length];
        var weights = new double[controls.Length];
        for (var i = 0; i < far.ControlPoints.Length; i++)
        {
            var point = far.ControlPoints[i];
            controls[2 * i] = point;
            controls[2 * i + 1] = point.Along(floor.ZAxis, depth).Along(point.OffsetFrom(floor.Origin), depth / boreRadius);
            weights[2 * i] = weights[2 * i + 1] = far.Weights[i];
        }
        return new(far.Degree, 1, controls, far.Knots, [0, 0, depth, depth], weights);
    }

    private static BrepFace AttachConsumedBoreChamferDefinition(BrepFace face, PeriodicBand band, BrepFace cylinder,
        PlanarSurface3d cap, AffineSurfaceChart chart, BSplineCurve top, ExactChamfer size, bool capFirst, double tolerance)
    {
        var domain = band.Surface.ActiveSurfaceBounds;
        var leader = band.Surface.CreateIsoCurveAtV(domain.V.Max);
        var depth = domain.V.Length;
        var planarControls = new HomogeneousPoint2d[top.ControlPoints.Length];
        for (var i = 0; i < planarControls.Length; i++)
        {
            var point = chart.ParametersOf(top.ControlPoints[i]);
            var w = top.Weights[i];
            planarControls[i] = new(new(point.X * w, point.Y * w), w);
        }
        var planarSeed = new HomogeneousBSplineCurve2d(top.Degree, planarControls, top.Knots);
        var boreSeed = new BSplineCurve2d(1, [new(domain.U.Min, domain.V.Min), new(domain.U.Max, domain.V.Min)],
            [domain.U.Min, domain.U.Min, domain.U.Max, domain.U.Max]);
        var axis = ((CylinderFaceLabel)cylinder.SurfaceLabel!).Frame.ZAxis;
        var reverseCapNormal = cap.AxisU.Cross(cap.AxisV).Dot(axis) > 0;
        var contactTolerance = Math.Min(1e-9, tolerance / 16);
        var definition = capFirst
            ? ExactRoundBuilder.CreateChamferSurface(cap, cylinder.NurbsForm, leader, planarSeed, boreSeed, size,
                reverseFirstNormal: reverseCapNormal, tolerance: contactTolerance)
            : ExactRoundBuilder.CreateChamferSurface(cylinder.NurbsForm, cap, leader, boreSeed, planarSeed, size,
                reverseSecondNormal: reverseCapNormal, tolerance: contactTolerance);
        var map = new ProceduralBlendParameterMap(new(0, capFirst ? 1 : 0), new(1, (capFirst ? -1 : 1) / depth));
        // The edge proof adds the trim-lift gap to this form bound. Reserve room for both within the caller's tolerance.
        return face.WithProceduralBlend(definition, tolerance / 2, map);
    }
}
