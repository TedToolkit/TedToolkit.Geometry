// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/tests/wr697_end_and_join.rs::a_mixed_convexity_end_on_a_sloped_wall_has_its_closed_form.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record SlopedLedgeStock(double FarX, double StepX, double TopX, double FrontY, double BackY,
        double BaseZ, double LedgeZ, double TopZ);

    internal bool TryRoundSlopedLedge(BrepEdgeRound selection, double proof, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId roundFace)
    {
        result = null;
        roundFace = default;
        try
        {
            if (ReadSlopedLedgeStock(selection.Edge, proof, cancellationToken) is not { } stock)
                return false;
            var radius = selection.Radius;
            var room = 64 * Math.Max(Tolerance, proof);
            var rise = stock.TopZ - stock.LedgeZ;
            var slope = (stock.TopX - stock.StepX) / rise;
            var length = stock.FarX - stock.StepX + rise;
            var frontRail = stock.LedgeZ - radius;
            var topRail = stock.FrontY + radius;
            var nearX = stock.StepX - slope * radius;
            if (!(radius > room && frontRail - stock.BaseZ > room && stock.BackY - topRail > room &&
                  stock.FarX - nearX > room && rise + slope * (radius / 2) > room) ||
                !Frame3d.TryCreateOrthonormal(new(stock.StepX, topRail, frontRail), new(0, -1, 0),
                    new(0, 0, 1), out var circle))
                return false;

            // Continue the near cap along the authored sloped support. The far cap remains beyond the stock.
            var start = new Point3d(0, stock.FrontY, frontRail);
            var end = new Point3d(0, topRail, stock.LedgeZ);
            if (!Frame3d.TryCreateOrthonormal(new(0, topRail, frontRail), new(0, -1, 0),
                    new(0, 0, 1), out var section))
                return false;
            var arc = new CircularArc3d(new(section, radius), 0, Math.PI / 2).ToBSplineCurve();
            var controls = arc.ControlPoints.ToArray();
            var roundoff = Math.Min(proof / 16, CertifiedGeometry.Gamma(64) * Math.Max(radius,
                Math.Max(start.MaximumMagnitude, end.MaximumMagnitude)));
            if (!FitsSlopedLedgePoint(controls[0], start, roundoff) || !FitsSlopedLedgePoint(controls[^1], end, roundoff))
                return false;
            controls[0] = start;
            controls[^1] = end;
            arc = new(arc.Degree, controls, arc.Knots, arc.Weights);
            var outsideY = stock.FrontY - radius / 2;
            var outsideZ = stock.LedgeZ + radius / 2;
            Point3d a = new(0, outsideY, frontRail), b = new(0, topRail, outsideZ), c = new(0, outsideY, outsideZ);
            var tool = BrepPrimitives.CreateLinearSweep([Line(a, start), arc, Line(end, b), Line(b, c), Line(c, a)],
                new(1, 0, 0), length);
            var shear = new Transform3d(new(stock.StepX - slope * stock.LedgeZ, 0, 0), new(1, 0, 0),
                new(0, 1, 0), new(slope, 0, 1));
            var cut = Boolean(this, tool.Transform(shear), BrepBooleanOperation.Difference, cancellationToken: cancellationToken)
                .WithTolerance(Tolerance);
            var support = new CylinderSurface3d(circle, radius);
            if (!HasHeldSlopedLedgeCarriers(cut, selection.Edge, stock, proof, cancellationToken) ||
                !cut.TryReadSlopedLedgeBand(support, nearX, frontRail, topRail, stock, proof, out var face) ||
                !cut.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !cut.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            var faces = (BrepFace[])cut._faces.Clone();
            faces[face] = faces[face].WithSurfaceLabel(new CylinderFaceLabel(circle, radius));
            result = new(cut._vertices, cut._edges, cut._loops, faces, cut._shells, cut._regions,
                cut._authoredRadialUses, tolerance: cut.Tolerance);
            roundFace = new(face);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
    }

    private SlopedLedgeStock? ReadSlopedLedgeStock(BrepEdgeId guide, double proof, CancellationToken token)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (8, 18, 12, 8) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || !(Tolerance > 0 && double.IsFinite(Tolerance)) ||
            _vertices.Any(vertex => vertex.MassAttribute is not null || !vertex.Point.IsFinite ||
                !(vertex.Tolerance >= 0 && vertex.Tolerance <= Tolerance)))
            return null;
        var points = _vertices.Select(vertex => vertex.Point).ToArray();
        var x = points.Select(point => point.X).Distinct().Order().ToArray();
        var y = points.Select(point => point.Y).Distinct().Order().ToArray();
        var z = points.Select(point => point.Z).Distinct().Order().ToArray();
        var room = 64 * Math.Max(proof, Tolerance);
        if (x.Length != 4 || y.Length != 2 || z.Length != 3 ||
            new[] { x[1] - x[0], x[2] - x[1], x[3] - x[2], y[1] - y[0], z[1] - z[0], z[2] - z[1] }
                .Any(span => !(span > room && double.IsFinite(span))))
            return null;

        var front = ReadProfile(y[0]);
        var back = ReadProfile(y[1]);
        if (!points.ToHashSet().SetEquals(front.Concat(back)) ||
            GetEdge(guide) is not { Curve: LineSegment3d, StartVertex: { } start, EndVertex: { } end } ||
            !(points[start.Index] == front[2] && points[end.Index] == front[3] ||
              points[start.Index] == front[3] && points[end.Index] == front[2]))
            return null;

        var matched = new HashSet<int>();
        if (!Match(front, out var frontFace) || !Match(back, out _))
            return null;
        for (var i = 0; i < front.Length; i++)
        {
            var next = (i + 1) % front.Length;
            if (!Match([front[i], front[next], back[next], back[i]], out var face))
                return null;
            if (i == 2 && (GetRadialEdgeUses(guide) is not [var first, var last] ||
                !(first.Face.Index == frontFace && last.Face.Index == face ||
                  first.Face.Index == face && last.Face.Index == frontFace)))
                return null;
        }

        for (var i = 0; i < _edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge is not { StartVertex: { } a, EndVertex: { } b, CurveLabel: null, IsNativeBareLine: null, NativeLineBasis: null,
                    MassAttribute: null } ||
                edge.Curve is not (LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true }) ||
                !(edge.Tolerance >= 0 && edge.Tolerance <= Tolerance) || GetRadialEdgeUses(new(i)) is not [_, _] ||
                !FitsSlopedLedgePoint(edge.Curve.Evaluate(edge.Interval.Min), points[a.Index], proof) ||
                !FitsSlopedLedgePoint(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left), points[b.Index], proof) ||
                !TryBoundEdgeTrimGap(new(i), proof, out _, token))
                return null;
        }
        return CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            CheckOutwardSolid(cancellationToken: token).IsOutward ? new(x[3], x[2], x[1], y[0], y[1], z[0], z[1], z[2]) : null;

        Point3d[] ReadProfile(double ordinate) =>
        [
            new(x[0], ordinate, z[0]), new(x[3], ordinate, z[0]), new(x[3], ordinate, z[1]),
            new(x[2], ordinate, z[1]), new(x[1], ordinate, z[2]), new(x[0], ordinate, z[2]),
        ];

        bool Match(Point3d[] outline, out int match)
        {
            match = -1;
            for (var i = 0; i < _faces.Length; i++)
            {
                var face = _faces[i];
                if (face is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                        ScrewSweepDefinition: null, DraftedSurface: null, MassAttribute: null, Tolerance: 0 } ||
                    face.Loops is not [var id] || !FollowsOutline(GetLoop(id), outline))
                    continue;
                if (match >= 0)
                    return false;
                match = i;
            }
            return match >= 0 && matched.Add(match);
        }

        bool FollowsOutline(BrepLoop loop, Point3d[] outline)
        {
            if (loop.Vertex is not null || loop.TrimCount != outline.Length || loop.Edges.Length != outline.Length)
                return false;
            var starts = new HashSet<int>();
            foreach (var use in loop.Edges)
            {
                var edge = GetEdge(use.Edge);
                if (edge.StartVertex is not { } from || edge.EndVertex is not { } to)
                    return false;
                var a = Array.IndexOf(outline, points[from.Index]);
                var b = Array.IndexOf(outline, points[to.Index]);
                var distance = Math.Abs(a - b);
                if (a < 0 || b < 0 || distance != 1 && distance != outline.Length - 1 ||
                    !starts.Add(use.IsReversed ? b : a))
                    return false;
            }
            return true;
        }
    }

    private bool HasHeldSlopedLedgeCarriers(Brep cut, BrepEdgeId guide, SlopedLedgeStock stock, double proof,
        CancellationToken token)
    {
        if ((cut._faces.Length, cut._edges.Length, cut._vertices.Length, cut._loops.Length) != (9, 21, 14, 9) ||
            !cut.IsManifoldSolid || cut.GetMaterialCensus() != (1, 0) || cut.Tolerance != Tolerance)
            return false;

        var selected = GetEdge(guide);
        var first = selected.StartVertex!.Value;
        var last = selected.EndVertex!.Value;
        for (var i = 0; i < _vertices.Length; i++)
        {
            if (i == first.Index || i == last.Index)
                continue;
            var original = _vertices[i];
            var matches = cut._vertices.Where(vertex => vertex.Point == original.Point).Take(2).ToArray();
            if (matches is not [var held] || held.Tolerance != original.Tolerance)
                return false;
        }
        foreach (var original in _faces)
            if (cut._faces.Count(face => face.Plane is { } plane && original.Plane is { } held &&
                    plane.Origin == held.Origin && plane.AxisU == held.AxisU && plane.AxisV == held.AxisV &&
                    face.Tolerance == original.Tolerance) != 1)
                return false;

        var shortened = 0;
        var extended = 0;
        for (var i = 0; i < _edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (i == guide.Index)
                continue;
            var original = _edges[i];
            var oldStart = original.StartVertex!.Value;
            var oldEnd = original.EndVertex!.Value;
            var cutsStart = oldStart == first || oldStart == last;
            var cutsEnd = oldEnd == first || oldEnd == last;
            if ((cutsStart || cutsEnd) &&
                GetVertex(cutsStart ? oldEnd : oldStart).Point == new Point3d(stock.TopX, stock.FrontY, stock.TopZ))
            {
                // The front edge on the sloped wall extends below its former endpoint.
                extended++;
                continue;
            }
            if (cutsStart || cutsEnd)
                shortened++;

            var found = -1;
            for (var j = 0; j < cut._edges.Length; j++)
            {
                var edge = cut._edges[j];
                if (edge.Tolerance != original.Tolerance || edge.RayTraversalIsReversed != original.RayTraversalIsReversed ||
                    !(Equals(edge.Curve, original.Curve) || SameSplitSpline(edge.Curve, original.Curve)) ||
                    (cutsStart ? edge.Interval.Min <= original.Interval.Min : edge.Interval.Min != original.Interval.Min) ||
                    (cutsEnd ? edge.Interval.Max >= original.Interval.Max : edge.Interval.Max != original.Interval.Max))
                    continue;
                if (found >= 0)
                    return false;
                found = j;
            }
            if (found < 0 || !cut.TryBoundEdgeTrimGap(new(found), proof, out _, token))
                return false;
        }
        return shortened == 3 && extended == 1;
    }

    private bool TryReadSlopedLedgeBand(CylinderSurface3d support, double nearX, double frontRail, double topRail,
        SlopedLedgeStock stock, double proof, out int found)
    {
        found = -1;
        Point3d[] ends =
        [
            new(nearX, stock.FrontY, frontRail), new(stock.FarX, stock.FrontY, frontRail),
            new(stock.StepX, topRail, stock.LedgeZ), new(stock.FarX, topRail, stock.LedgeZ),
        ];
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            if (face is not { Plane: null, SurfaceLabel: null } || face.Loops is not [var loop] ||
                face.Surface is not { DegreeU: 1, DegreeV: 2, Weights.IsEmpty: false } ||
                !face.Surface.LiesOnAnalyticSupport(support))
                continue;
            var corners = GetLoop(loop).Edges.ToArray().SelectMany(use =>
            {
                var edge = GetEdge(use.Edge);
                return new[] { edge.StartVertex!.Value, edge.EndVertex!.Value };
            }).Distinct().ToArray();
            if (corners.Length != ends.Length || !ends.All(point => corners.Count(id =>
                    FitsSlopedLedgePoint(GetVertex(id).Point, point, proof)) == 1) || found >= 0)
                return false;
            found = i;
        }
        return found >= 0;
    }

    private static bool FitsSlopedLedgePoint(Point3d actual, Point3d expected, double proof) =>
        actual == expected || (new RoundedVector3d(actual) - new RoundedVector3d(expected)).ScaledLength().High <= proof;
}
