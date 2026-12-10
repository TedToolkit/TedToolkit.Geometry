// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exact cylinder sections used when a selected planar notch wall moves.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep? CreateCylindricalNotchCell(Frame3d cylinder, double radius, Frame3d firstFace,
        Frame3d secondFace, double bodyTolerance, double tolerance, CancellationToken cancellationToken)
    {
        var axis = cylinder.ZAxis;
        var first = ReadNotchHeight(cylinder, radius, firstFace);
        var second = ReadNotchHeight(cylinder, radius, secondFace);
        var lower = Math.Min(first.Minimum, second.Minimum);
        var upper = Math.Max(first.Maximum, second.Maximum);
        var top = upper + tolerance;
        if (!(lower > 4 * tolerance && top > upper && double.IsFinite(top)))
            return null;

        // A positive axis component means the removed intersection of the two positive
        // halfspaces starts above the greater of the two planar heights.
        var cosine = first.Cosine - second.Cosine;
        var sine = first.Sine - second.Sine;
        var constant = first.Center - second.Center;
        var amplitude = double.Hypot(cosine, sine);
        if (!(Math.Abs(constant) + 4 * tolerance < amplitude &&
              Math.Abs(constant + cosine) > 4 * tolerance))
            return null;
        var phase = Math.Atan2(sine, cosine);
        var angle = Math.Acos(-constant / amplitude);
        var firstCut = NormalizeNotchAngle(phase - angle);
        var secondCut = NormalizeNotchAngle(phase + angle);
        if (firstCut > secondCut)
            (firstCut, secondCut) = (secondCut, firstCut);
        var angularMargin = 4 * tolerance / radius;
        if (!(firstCut > angularMargin && secondCut - firstCut > angularMargin &&
              Math.Tau - secondCut > angularMargin))
            return null;

        var label = new CylinderFaceLabel(cylinder, radius);
        var chart = SurfaceSplineForm.Create(label, new(0, 0, Math.Tau, top));
        var surface = chart.Spline;
        var domain = chart.ModeledDomain;
        var a = chart.ToSplineParameters(new(firstCut, 0)).X;
        var b = chart.ToSplineParameters(new(secondCut, 0)).X;
        var intervals = new ParameterInterval[] { new(domain.U.Min, a), new(a, b), new(b, domain.U.Max) };
        if (intervals.Any(interval => !(interval.Length > 0)))
            return null;

        var primary = constant + cosine > 0 ? firstFace : secondFace;
        var secondary = constant + cosine > 0 ? secondFace : firstFace;
        var primaryPlane = new PlanarSurface3d(primary.Origin, primary.XAxis, primary.YAxis);
        var secondaryPlane = new PlanarSurface3d(secondary.Origin, secondary.XAxis, secondary.YAxis);
        var sections = new CylinderPlaneIntersectionCurve[3];
        // Reuse the wall's rational ring so the two analytic trims use the same spatial edge clock.
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var ring = surface.CreateIsoCurveAtV(0, intervals[i]);
            var (plane, normal) = i == 1 ? (secondaryPlane, secondary.ZAxis) : (primaryPlane, primary.ZAxis);
            sections[i] = SurfaceIntersections.FitCylindricalRulingSection(ring, 0, axis, true, plane, normal, tolerance / 4);
        }

        var boundary = new SolidBoundary(bodyTolerance);
        var (bottom, rim) = AddConicEnd(boundary, surface, 0, radius);
        if (rim is not { } bottomEdge)
            return null;
        var ends = new BrepVertexId[3];
        for (var i = 0; i < sections.Length; i++)
            ends[i] = boundary.AddVertex(sections[i].Curve.Evaluate(sections[i].Curve.DomainStart));
        var arcs = new BrepEdgeId[3];
        for (var i = 0; i < arcs.Length; i++)
        {
            var section = sections[i].Curve;
            var end = ends[(i + 1) % ends.Length];
            if (!(section.Evaluate(section.DomainEnd, SplineKnotSide.Left).OffsetFrom(boundary.GetPoint(end)).Length <=
                  Math.Min(bodyTolerance, tolerance) / 4))
                return null;
            arcs[i] = boundary.AddSplineEdge(section, ends[i], end);
        }

        var seamHeight = sections[0].CylinderParameters.Evaluate(intervals[0].Min).Y;
        var low = new Point3d(domain.U.Min, 0, 0);
        var high = new Point3d(domain.U.Max, 0, 0);
        BrepTrim[] wall =
        [
            new(bottomEdge, null, false, new LineSegment3d(low, high).ToBSplineCurve().Reparameterize(domain.U)),
            new(boundary.LineUse(bottom, ends[0], high, new(domain.U.Max, seamHeight, 0))),
            new(arcs[2], null, true, sections[2].CylinderParameters),
            new(arcs[1], null, true, sections[1].CylinderParameters),
            new(arcs[0], null, true, sections[0].CylinderParameters),
            new(boundary.LineUse(ends[0], bottom, new(domain.U.Min, seamHeight, 0), low)),
        ];
        boundary.AddTrimmedFace(surface, wall, label);
        AddConicCap(boundary, cylinder, radius, bottomEdge, bottom: true);

        // Both planes traverse their upper rim in increasing angular order and share the weld line in opposite directions.
        AddNotchPlane(primary, primaryPlane, [2, 0], ends[1], ends[2]);
        AddNotchPlane(secondary, secondaryPlane, [1], ends[2], ends[1]);
        return BindExactTrimEndpoints(boundary.Build(), Math.Min(bodyTolerance, tolerance) / 4, cancellationToken);

        void AddNotchPlane(Frame3d frame, PlanarSurface3d plane, int[] spans, BrepVertexId start, BrepVertexId end)
        {
            var bounds = Bounds2d.Empty;
            var trims = new BrepEdgeUse[spans.Length + 1];
            for (var i = 0; i < spans.Length; i++)
            {
                var span = spans[i];
                var parameters = sections[span].PlaneParameters;
                trims[i] = new(arcs[span], false, parameters);
                foreach (var uv in parameters.ControlPoints)
                    bounds = bounds.Include(new Point2d(uv.X, uv.Y));
            }
            var from = frame.DropToPlane(boundary.GetPoint(start));
            var to = frame.DropToPlane(boundary.GetPoint(end));
            trims[^1] = boundary.LineUse(start, end, new(from.X, from.Y, 0), new(to.X, to.Y, 0));
            var u = bounds.U;
            var v = bounds.V;
            boundary.AddPlanarFace(plane, new(u.Min - tolerance, v.Min - tolerance, u.Max + tolerance, v.Max + tolerance), [trims]);
        }
    }

    private static Brep? BindExactTrimEndpoints(Brep body, double limit, CancellationToken cancellationToken)
    {
        var vertices = body.Vertices.ToArray();
        var endpointGaps = new double[vertices.Length];
        var supportGaps = new double[vertices.Length];
        for (var j = 0; j < body.Faces.Length; j++)
        {
            var face = body.Faces[j];
            var loop = body.GetLoop(face.Loops[0]);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                var use = new BrepEdgeUseReference(new(j), 0, i, trim.IsReversed);
                if (!ReadEndpoint(face, use, trim, atEnd: false) || !ReadEndpoint(face, use, trim, atEnd: true))
                    return null;
            }
        }

        var changed = false;
        for (var i = 0; i < vertices.Length; i++)
        {
            if (endpointGaps[i] == 0)
                continue;
            var gap = Math.Max(endpointGaps[i], supportGaps[i]);

            // Full checks vertex/edge and vertex/face gaps against half the vertex zone.
            // Keep the conics and both trims unchanged and publish only the measured local vertex zone.
            vertices[i] = vertices[i] with { Tolerance = Math.BitIncrement(2 * gap) };
            changed = true;
        }
        return changed ? new Brep(vertices, body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance) : body;

        bool ReadEndpoint(BrepFace face, BrepEdgeUseReference use, BrepTrim trim, bool atEnd)
        {
            if (trim.ParameterCurve is null || body.GetEdgeUseVertexGap(use, atEnd) is not { FaceFoot: { } foot } gap ||
                !gap.VertexPoint.TryGetDistance(gap.EdgePoint, out var edgeDistance) ||
                !gap.VertexPoint.TryGetDistance(foot.Point, out var supportDistance))
                return false;

            var uv = body.EvaluateParameterTrim(trim, atEnd ? 1 : 0);
            var lift = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.NurbsForm.Evaluate(uv.X, uv.Y);
            if (!gap.VertexPoint.TryGetDistance(lift, out var trimDistance))
                return false;
            var endpoint = Math.Max(UpperBound(edgeDistance, gap.EdgeDistance),
                UpperBound(trimDistance, lift.OffsetFrom(gap.VertexPoint).Length));
            var support = UpperBound(supportDistance, foot.Distance);
            if (!(Math.Max(endpoint, support) <= limit))
                return false;

            var index = gap.Vertex.Index;
            endpointGaps[index] = Math.Max(endpointGaps[index], endpoint);
            supportGaps[index] = Math.Max(supportGaps[index], support);
            return true;
        }

        static double UpperBound(DistanceWithError distance, double measured) =>
            distance is { Value: 0, ErrorBound: 0 } ? measured :
                Math.Max(measured, Math.BitIncrement(distance.Value + distance.ErrorBound));
    }

    private readonly record struct NotchHeight(double Center, double Cosine, double Sine)
    {
        public double Minimum => Center - double.Hypot(Cosine, Sine);
        public double Maximum => Center + double.Hypot(Cosine, Sine);
    }

    private static NotchHeight ReadNotchHeight(Frame3d cylinder, double radius, Frame3d plane)
    {
        var normal = plane.ZAxis;
        var scale = normal.Dot(cylinder.ZAxis);
        return new(plane.Origin.OffsetFrom(cylinder.Origin).Dot(normal) / scale,
            -radius * normal.Dot(cylinder.XAxis) / scale, -radius * normal.Dot(cylinder.YAxis) / scale);
    }

    private static double NormalizeNotchAngle(double angle)
    {
        var normalized = angle % Math.Tau;
        return normalized < 0 ? normalized + Math.Tau : normalized;
    }
}
