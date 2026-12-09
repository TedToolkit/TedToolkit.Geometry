// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the supported sheet deformation in SolidCore's deform/brep.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryMorphRectangularSheet(SurfaceMorphMap map, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? body)
    {
        body = null;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (1, 4, 4, 1) ||
            GetMaterialCensus() != (0, 0))
            return false;
        var face = _faces[0];
        if (face.Loops.Length != 1 || face.Loops[0].Index != 0 || face.ProceduralBlend is not null ||
            face.ProceduralSweep is not null || face.DraftedSurface is not null || face.OffsetDefinition is not null ||
            face.ScrewSweepDefinition is not null)
            return false;
        try
        {
            var source = face.Surface;
            var domain = source.ActiveSurfaceBounds;
            if (!map.TryReuseTargetChart(source, domain, tolerance / 2, out var target, out var roundoff) || !map.ProvesRegularSheetChart(target) ||
                _loops[0].Vertex is not null || _loops[0].TrimCount != 4 ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;

            var edges = (BrepEdge[])_edges.Clone();
            var vertices = (BrepVertex[])_vertices.Clone();
            var placedVertices = new bool[vertices.Length];
            var sides = 0;
            var usedEdges = 0;
            for (var i = 0; i < 4; i++)
            {
                token.ThrowIfCancellationRequested();
                var trim = _loops[0].GetTrim(i);
                if (trim.Edge is not { } id || trim.SingularVertex is not null ||
                    (usedEdges & (1 << id.Index)) != 0 ||
                    !TryReadSheetMorphTrim(trim.ParameterCurve, out var start, out var end))
                    return false;
                var edge = _edges[id.Index];
                if (edge.StartVertex is not { } from || edge.EndVertex is not { } to || edge.CurveLabel is not null ||
                    !domain.Contains(start) || !domain.Contains(end))
                    return false;

                var alongU = start.Y == end.Y;
                var range = alongU ? domain.U : domain.V;
                var fixedParameter = alongU ? start.Y : start.X;
                var first = alongU ? start.X : start.Y;
                var last = alongU ? end.X : end.Y;
                var fixedRange = alongU ? domain.V : domain.U;
                if ((!alongU && start.X != end.X) ||
                    !range.HasSameBounds(Math.Min(first, last), Math.Max(first, last)) ||
                    (fixedParameter != fixedRange.Min && fixedParameter != fixedRange.Max) ||
                    edge.Interval != range || !range.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;

                var key = (alongU ? 1 : 4) * (fixedParameter == fixedRange.Min ? 1 : 2);
                if ((sides & key) != 0 || !MatchesOriginalEdge(edge, source.Evaluate(start.X, start.Y), source.Evaluate(end.X, end.Y)))
                    return false;
                var spatial = alongU ? target.CreateIsoCurveAtV(fixedParameter, range) : target.CreateIsoCurveAtU(fixedParameter, range);
                if (first > last)
                    spatial = spatial.Reverse();
                if (!range.HasSameBounds(spatial.DomainStart, spatial.DomainEnd) ||
                    !Place(from.Index, target.Evaluate(start.X, start.Y)) || !Place(to.Index, target.Evaluate(end.X, end.Y)))
                    return false;
                edges[id.Index] = edge with { Curve = spatial };
                sides |= key;
                usedEdges |= 1 << id.Index;
            }

            if (placedVertices.Any(placed => !placed))
                return false;
            var deformed = new BrepFace(target, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute,
                face.ModeledDomain).WithTolerance(face.Tolerance);
            var candidate = new Brep(vertices, edges, _loops, [deformed], _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;
            var liftAllowance = ((RoundedInterval)tolerance).TightSubtract(roundoff).Low;
            for (var i = 0; i < edges.Length; i++)
                if (!candidate.TryBoundEdgeTrimGap(new(i), liftAllowance, out _, token))
                    return false;
            body = candidate;
            return true;

            bool MatchesOriginalEdge(BrepEdge edge, Point3d a, Point3d b)
            {
                if (_vertices[edge.StartVertex!.Value.Index].Point != a || _vertices[edge.EndVertex!.Value.Index].Point != b)
                    return false;
                return edge.Curve switch
                {
                    LineSegment3d line => edge.Interval.HasSameBounds(0, 1) && line.Start == a && line.End == b,
                    BSplineCurve spline => spline.Degree == 1 && spline.Weights.IsEmpty && spline.ControlPoints.Length == 2 &&
                        edge.Interval.HasSameBounds(spline.DomainStart, spline.DomainEnd) &&
                        spline.ControlPoints[0] == a && spline.ControlPoints[1] == b,
                    _ => false,
                };
            }

            bool Place(int index, Point3d point)
            {
                if (placedVertices[index])
                    return vertices[index].Point == point;
                placedVertices[index] = true;
                vertices[index] = vertices[index] with { Point = point };
                return true;
            }
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadSheetMorphTrim(ICurve3d guide, out Point2d start, out Point2d end)
    {
        start = end = default;
        var curve = guide is BoundedUvCurve bounded ? bounded.Source : guide;
        if (curve.DomainStart != guide.DomainStart || curve.DomainEnd != guide.DomainEnd)
            return false;
        if (curve is BSplineCurve2d planar)
        {
            if (planar.Degree != 1 || planar.ControlPoints.Length != 2)
                return false;
            start = planar.ControlPoints[0];
            end = planar.ControlPoints[1];
            return true;
        }
        var spatial = curve is LineSegment3d segment ? segment.ToBSplineCurve() : curve as BSplineCurve;
        if (spatial is null || spatial.Degree != 1 || !spatial.Weights.IsEmpty || spatial.ControlPoints.Length != 2)
            return false;
        var points = spatial.ControlPoints;
        start = new(points[0].X, points[0].Y);
        end = new(points[1].X, points[1].Y);
        return points[0].Z == 0 && points[1].Z == 0;
    }
}
