// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the closed rim continuation in blend/fillet_solver/p2.rs for a consumed inner wall.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryRoundConsumedThroughBore(BrepEdgeId selected, double radius, double tolerance,
        CancellationToken cancellationToken, out BrepFaceId roundFace)
    {
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(radius > tolerance && tolerance > 0 && double.IsFinite(radius) && double.IsFinite(tolerance)) ||
            (uint)selected.Index >= (uint)_edges.Length || _faces.Length != 7 || _loops.Length != 9 ||
            _edges.Length != 15 || _vertices.Length != 10 || !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return null;
        try
        {
            var selectedEdge = GetEdge(selected);
            if (selectedEdge is not { StartVertex: { } vertex, CurveLabel: Circle3d circle, MassAttribute: null } ||
                selectedEdge.EndVertex != vertex || GetVertex(vertex).MassAttribute is not null ||
                GetRadialEdgeUses(selected) is not [var a, var b] || a.Face == b.Face)
                return null;
            var bore = GetFace(a.Face).SurfaceLabel is CylinderFaceLabel ? a.Face : b.Face;
            var cap = bore == a.Face ? b : a;
            var cylinder = GetFace(bore);
            var plane = GetFace(cap.Face);
            if (cylinder is not { SurfaceLabel: CylinderFaceLabel label, MassAttribute: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null } ||
                plane is not { Plane: not null, Loops: [_, var opening] } || cap.LoopIndex != 1 ||
                GetLoop(opening) is not { TrimCount: 1 } inner || inner.GetTrim(0) is not { Edge: { } rim } || rim != selected ||
                !AffineSurfaceChart.TryCreate(plane.Surface, out var chart) ||
                ReadPeriodicBand(cylinder, selected) is not { Swapped: false, ContactRow: 1 } band)
                return null;
            var domain = band.Surface.ActiveSurfaceBounds;
            var reach = Math.Min(1e-9, tolerance / 8);
            var depth = domain.V.Length;
            if (radius < depth || circle.Radius != label.Radius ||
                !CheckConsumedBoreCylinder(band.Surface, label, domain, reach) ||
                !HasConsumedBoreClearance(bore, cap.Face, band.FarRim.Edge, circle.Radius + radius, reach, cancellationToken) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;

            var opposite = GetEdge(band.FarRim.Edge);
            var oldSeam = GetEdge(band.Seam);
            if (opposite.StartVertex is not { } farVertex || opposite.EndVertex != farVertex ||
                oldSeam.MassAttribute is not null ||
                (oldSeam.StartVertex, oldSeam.EndVertex) != (farVertex, vertex) &&
                (oldSeam.StartVertex, oldSeam.EndVertex) != (vertex, farVertex))
                return null;
            var floor = label.Frame.Translate(label.Frame.ZAxis.Scale(domain.V.Min));
            var overrun = radius - depth;
            var center = overrun == 0 ? floor : floor.Translate(floor.ZAxis.Scale(-overrun));
            var torus = new TorusFaceLabel(center, label.Radius + radius, radius, Math.PI / 2);
            var surface = BuildConsumedBoreTorus(band.Surface.CreateIsoCurveAtV(domain.V.Min), floor, label.Radius,
                radius, depth, overrun, out var bottomRadius);
            if (!surface.LiesOnAnalyticSupport(new TorusSurface3d(center, torus.MajorRadius, radius, torus.TubeStartRadians)))
                return null;
            var vLow = surface.DomainV.Start;
            var vHigh = surface.DomainV.End;
            if (BuildConsumedBoreOpening(selectedEdge, circle, torus.MajorRadius, surface.CreateIsoCurveAtV(vLow),
                    band.ContactRim.Increases, chart, inner.GetTrim(0)) is not { } top)
                return null;
            var seam = surface.CreateIsoCurveAtU(domain.U.Min);
            if (oldSeam.StartVertex == farVertex)
                seam = seam.Reverse();

            var vertices = _vertices.ToArray();
            var edges = _edges.ToArray();
            var faces = _faces.ToArray();
            var loops = _loops.ToArray();
            var shells = _shells.ToArray();
            vertices[vertex.Index] = vertices[vertex.Index] with { Point = top.Start };
            edges[selected.Index] = top.Edge;
            edges[band.Seam.Index] = oldSeam with { Curve = seam.Reparameterize(oldSeam.Interval), CurveLabel = null };
            loops[opening.Index] = new([top.Trim], vertex: null);
            if (overrun > 0)
            {
                if (opposite is not { CurveLabel: Circle3d bottomCircle, MassAttribute: null } ||
                    GetVertex(farVertex).MassAttribute is not null ||
                    ReadConsumedBoreOppositeCap(bore, band.FarRim.Edge) is not { } lower ||
                    BuildConsumedBoreOpening(opposite, bottomCircle, bottomRadius, surface.CreateIsoCurveAtV(vHigh),
                        band.FarRim.Increases, lower.Chart, lower.Trim) is not { } bottom)
                    return null;
                vertices[farVertex.Index] = vertices[farVertex.Index] with { Point = bottom.Start };
                edges[band.FarRim.Edge.Index] = bottom.Edge;
                loops[lower.Opening.Index] = new([bottom.Trim], vertex: null);
            }

            // The positive torus meridian runs from the widened opening to the far rim.
            // Reverse the face's chart orientation and coedge walks together, retaining the same material side.
            var wallLoop = cylinder.Loops[0];
            var original = GetLoop(wallLoop);
            var trims = new BrepTrim[original.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = original.GetTrim(trims.Length - 1 - i);
                var clock = GetEdge(trim.Edge!.Value).Interval;
                var from = trim.ParameterCurve.Evaluate(clock.Min);
                var to = trim.ParameterCurve.Evaluate(clock.Max, SplineKnotSide.Left);
                trims[i] = trim with
                {
                    IsReversed = !trim.IsReversed,
                    ParameterCurve = BrepPrimitives.RingIsoTrim(ReverseWallUv(from), ReverseWallUv(to), clock),
                };
            }
            loops[wallLoop.Index] = new(trims, vertex: null);
            faces[bore.Index] = new BrepFace(surface, [wallLoop], !cylinder.FirstSideIsReversed, modeledDomain: surface.ActiveSurfaceBounds,
                surfaceLabel: torus).WithTolerance(cylinder.Tolerance);
            for (var i = 0; i < shells.Length; i++)
            {
                var shell = shells[i];
                var uses = shell.Faces.ToArray();
                var index = Array.FindIndex(uses, use => use.Face == bore);
                if (index < 0)
                    continue;
                uses[index] = uses[index] with { IsReversed = !uses[index].IsReversed };
                shells[i] = new(shell.Region, uses, shell.WireEdges.ToArray(), shell.Vertex, shell.AuthoredFaces.Length);
            }
            var result = new Brep(vertices, edges, loops, faces, shells, _regions, tolerance: Tolerance);
            if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !result.TryBoundEdgeTrimGap(selected, tolerance, out _, cancellationToken) ||
                !result.TryBoundEdgeTrimGap(band.FarRim.Edge, tolerance, out _, cancellationToken) ||
                !result.TryBoundEdgeTrimGap(band.Seam, tolerance, out _, cancellationToken))
                return null;
            roundFace = bore;
            return result;

            Point3d ReverseWallUv(Point3d old) => new(old.X <= domain.U.Midpoint ? domain.U.Min : domain.U.Max,
                old.Y <= domain.V.Midpoint ? vHigh : vLow, 0);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private (BrepLoopId Opening, BrepTrim Trim, AffineSurfaceChart Chart)? ReadConsumedBoreOppositeCap(
        BrepFaceId bore, BrepEdgeId opposite)
    {
        if (GetRadialEdgeUses(opposite) is not [var first, var last] || first.Face == last.Face ||
            first.Face != bore && last.Face != bore)
            return null;
        var occurrence = first.Face == bore ? last : first;
        var face = GetFace(occurrence.Face);
        if (face is not { Plane: not null, Loops: [_, var opening] } || occurrence.LoopIndex != 1 ||
            GetLoop(opening) is not { TrimCount: 1 } loop || loop.GetTrim(0) is not { Edge: { } edge } trim ||
            edge != opposite || !AffineSurfaceChart.TryCreate(face.Surface, out var chart))
            return null;
        return (opening, trim, chart);
    }

    private static (BrepEdge Edge, BrepTrim Trim, Point3d Start)? BuildConsumedBoreOpening(BrepEdge source, Circle3d circle,
        double radius, BSplineCurve rail, bool increases, AffineSurfaceChart chart, BrepTrim oldTrim)
    {
        var spatial = (increases ? rail : rail.Reverse()).Reparameterize(source.Interval);
        if (!HomogeneousBSplineCurve.MatchesConic(spatial, circle.Frame, radius, radius))
            return null;
        var uv = new HomogeneousPoint2d[spatial.ControlPoints.Length];
        for (var i = 0; i < uv.Length; i++)
        {
            var point = chart.ParametersOf(spatial.ControlPoints[i]);
            if (!chart.U.Contains(point.X) || !chart.V.Contains(point.Y))
                return null;
            var weight = spatial.Weights[i];
            uv[i] = new(new(point.X * weight, point.Y * weight), weight);
        }
        var trim = new HomogeneousBSplineCurve2d(spatial.Degree, uv, spatial.Knots);
        return (source with { Curve = spatial, CurveLabel = new Circle3d(circle.Frame, radius) },
            oldTrim with { ParameterCurve = trim }, spatial.ControlPoints[0]);
    }

    private bool HasConsumedBoreClearance(BrepFaceId bore, BrepFaceId cap, BrepEdgeId opposite, double radius,
        double tolerance, CancellationToken cancellationToken)
    {
        if (!CanReadPrismTopology() || GetPrismOrigin() is not { } origin || GetEdgeVertexBoxSize() is not { } size ||
            !TryGetPrismPlane(GetFace(cap), out var plane, out _) ||
            !Frame3d.TryCreateFromStep(origin, plane.ZAxis, plane.XAxis, out var frame))
            return false;
        var proof = Math.Min(size * 1e-10, tolerance);
        if (ReadPrismGeometry(frame, size, proof, cancellationToken) is not { } prism ||
            prism.Region.Holes.Length != 1 || prism.Region.Outer.Segments is not [ProfileLine, ProfileLine, ProfileLine, ProfileLine] ||
            ReadRetainedBore(prism.LowerFace, prism.UpperFace) != bore ||
            PrismCircle(prism.Region.Holes[0].Segments.AsSpan(), 8 * proof) is not { } hole)
            return false;
        var otherCap = prism.LowerFace == cap ? prism.UpperFace : prism.LowerFace;
        if (cap != prism.LowerFace && cap != prism.UpperFace ||
            GetRadialEdgeUses(opposite) is not [var first, var last] ||
            first.Face != otherCap && last.Face != otherCap)
            return false;
        var work = prism.PairWork;
        var clearance = 16 * prism.Corridor;
        if (!HasSeparatedPrismMaterial(prism.Region, clearance, ref work))
            return false;
        foreach (var line in prism.Region.Outer.Segments)
        {
            var direction = line.End.OffsetFrom(line.Start);
            if (direction.Cross(hole.Center.OffsetFrom(line.Start)) / direction.Length <= radius + clearance)
                return false;
        }
        return true;
    }

    private static bool CheckConsumedBoreCylinder(BSplineSurface surface, CylinderFaceLabel label, Bounds2d domain, double tolerance)
    {
        if (surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
            !surface.KnotsV.SequenceEqual([domain.V.Min, domain.V.Min, domain.V.Max, domain.V.Max]))
            return false;
        var source = SurfaceSplineForm.Create(label, new(0, domain.V.Min, Math.Tau, domain.V.Max)).Spline;
        if (!surface.Weights.SequenceEqual(source.Weights))
            return false;
        for (var i = 0; i < surface.ControlPoints.Length; i++)
            if (surface.ControlPoints[i].OffsetFrom(source.ControlPoints[i]).Length > tolerance)
                return false;
        return true;
    }

    private static BSplineSurface BuildConsumedBoreTorus(BSplineCurve far, Frame3d floor, double boreRadius,
        double radius, double depth, double overrun, out double bottomRadius)
    {
        // Intersect the round's meridian with the far cap. The triangle's vertical leg is the
        // overrun below the bore, so its other leg is sqrt(radius^2 - overrun^2).
        var ratio = overrun / radius;
        var leg = Math.Sqrt(depth) * Math.Sqrt(radius + overrun);
        var cutback = overrun * (overrun / (radius + leg));
        var middle = (overrun + cutback) / (1 + ratio);
        var angle = overrun == 0 ? Math.PI / 2 : Math.Acos(ratio);
        var meridianWeight = Math.Sqrt((1 + ratio) / 2);
        bottomRadius = boreRadius + cutback;
        var controls = new Point3d[3 * far.ControlPoints.Length];
        var weights = new double[controls.Length];
        for (var i = 0; i < far.ControlPoints.Length; i++)
        {
            var point = far.ControlPoints[i];
            var row = 3 * i;
            var radial = point.OffsetFrom(floor.Origin);
            var top = point.Along(floor.ZAxis, depth);
            controls[row] = top.Along(radial, radius / boreRadius);
            controls[row + 1] = overrun == 0 ? top : top.Along(radial, middle / boreRadius);
            controls[row + 2] = overrun == 0 ? point : point.Along(radial, cutback / boreRadius);
            weights[row] = weights[row + 2] = far.Weights[i];
            weights[row + 1] = far.Weights[i] * meridianWeight;
        }
        return new(far.Degree, 2, controls, far.Knots, [0, 0, 0, angle, angle, angle], weights);
    }
}
