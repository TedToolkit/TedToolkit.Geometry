// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the breakout cavity in solidcore-ops/src/offset/tests.rs, issue #29686.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    // The two spans of the CCW inset meet the enlarged bore at A and B. Only the
    // part from A to B stops at the floor. The inset cell itself is outward here.
    internal static Brep CreatePeriodicBoreCavity(BSplineCurve retained, BSplineCurve opening, Point3d center,
        double radius, double floor, double top, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var bottom = center.Z;
        if (!(center.IsFinite && double.IsFinite(tolerance) && tolerance > 0 && double.IsFinite(radius) &&
              radius > tolerance && double.IsFinite(top - bottom) && floor - bottom > tolerance && top - floor > tolerance))
            throw new InvalidOperationException("The inset bore or one of its walls has collapsed.");
        CheckProfile(retained);
        CheckProfile(opening);
        var a = opening.ControlPoints[0];
        var b = opening.ControlPoints[^1];
        if (!(a.OffsetFrom(b).Length > tolerance))
            throw new InvalidOperationException("The inset profiles do not meet at two distinct points on the bore.");

        // B to A follows the part of the circle inside the stock. Its sweep can
        // pass through a half-turn as the inset grows, independently of the seam.
        var start = Math.Atan2(b.Y - center.Y, b.X - center.X);
        var end = Math.Atan2(a.Y - center.Y, a.X - center.X);
        if (end <= start)
            end += Math.Tau;
        var frame = Frame3d.Identity.Translate(new(center.X, center.Y, top));
        var arc = new CircularArc3d(new Circle3d(frame, radius), start, end).ToBSplineCurve();

        // Root isolation and the angular evaluation round independently. Use
        // the exact conic's endpoints for every incident edge. A clamped
        // polynomial profile moves by at most the largest control correction.
        a = arc.ControlPoints[^1] with { Z = bottom };
        b = arc.ControlPoints[0] with { Z = bottom };
        retained = MatchEnds(retained, b, a);
        opening = MatchEnds(opening, a, b);

        var boundary = new SolidBoundary(tolerance);
        var aBottom = boundary.AddVertex(a);
        var bBottom = boundary.AddVertex(b);
        var aFloor = boundary.AddVertex(a with { Z = floor });
        var bFloor = boundary.AddVertex(b with { Z = floor });
        var aTop = boundary.AddVertex(a with { Z = top });
        var bTop = boundary.AddVertex(b with { Z = top });
        var retainedBottom = boundary.AddSplineEdge(retained, bBottom, aBottom);
        var retainedTop = boundary.AddSplineEdge(MapProfile(retained, p => p with { Z = top }), bTop, aTop);
        var openingBottom = boundary.AddSplineEdge(opening, aBottom, bBottom);
        var openingFloor = boundary.AddSplineEdge(MapProfile(opening, p => p with { Z = floor }), aFloor, bFloor);
        var boreTop = boundary.AddSplineEdge(arc, bTop, aTop);
        var boreFloor = boundary.AddSplineEdge(MapProfile(arc, p => p with { Z = floor }), bFloor, aFloor);

        // Split both generators at the floor to share the lower and upper edges
        // with their respective neighbours. Sweep the CCW bore arc down so that
        // the wall normal points into the bore.
        AddBand(retainedBottom, retainedTop, top - bottom, (bFloor, aFloor, (floor - bottom) / (top - bottom)));
        AddBand(openingBottom, openingFloor, floor - bottom);
        AddBand(boreTop, boreFloor, floor - top);
        AddCap(bottom, retainedBottom, openingBottom, downward: true);
        AddCap(floor, openingFloor, boreFloor);
        AddCap(top, retainedTop, boreTop, reverseSecond: true);

        var cell = boundary.Build();
        if (cell.GetMaterialCensus() != (1, 0) || !cell.CheckBrep(BrepValidationLevel.Full,
                cancellationToken: cancellationToken).IsValid)
            throw new InvalidOperationException("The inset bore does not enclose a valid cell.");
        var check = cell.CheckOutwardSolid(cancellationToken: cancellationToken);
        if (!check.IsOutward && (check.Status != BrepSolidCheckStatus.VolumeUnavailable ||
                cell.GetShellVolumeSign(new BrepShellId(0)) <= 0))
            throw new InvalidOperationException($"The inset bore cell failed the outward solid check ({check.Status}).");
        return cell;

        BSplineCurve MatchEnds(BSplineCurve profile, Point3d first, Point3d last)
        {
            var points = profile.ControlPoints.ToArray();
            if (!(points[0].OffsetFrom(first).Length <= tolerance / 32 &&
                  points[^1].OffsetFrom(last).Length <= tolerance / 32))
                throw new InvalidOperationException("The inset profile does not meet the bore within the fitting budget.");
            points[0] = first;
            points[^1] = last;
            return new(profile.Degree, points, profile.Knots);
        }

        void CheckProfile(BSplineCurve profile)
        {
            if (profile.Degree != 3 || !profile.IsClamped || !profile.Weights.IsEmpty)
                throw new InvalidOperationException("The inset profile must be a clamped polynomial cubic.");
            foreach (var point in profile.ControlPoints)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (Math.Abs(point.Z - bottom) > tolerance)
                    throw new InvalidOperationException("The inset profile leaves its base plane.");
            }
        }

        void AddBand(BrepEdgeId first, BrepEdgeId last, double height,
            (BrepVertexId Start, BrepVertexId End, double V)? split = null)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var profile = boundary.GetSplineEdge(first);
            var u0 = profile.DomainStart;
            var u1 = profile.DomainEnd;
            var loop = new List<BrepEdgeUse> { Rim(first, 0, false) };
            AddSide(boundary.End(first), boundary.End(last), u1, 0, 1, split?.End);
            loop.Add(Rim(last, 1, true));
            AddSide(boundary.Start(last), boundary.Start(first), u0, 1, 0, split?.Start);
            boundary.AddFace(BSplineSurface.CreateExtrusion(profile, new(0, 0, height), SurfaceParameterAxis.V),
                loop.ToArray());

            BrepEdgeUse Rim(BrepEdgeId edge, double v, bool reverse) =>
                new(edge, reverse, new BSplineCurve(1, [new(u0, v, 0), new(u1, v, 0)], [u0, u0, u1, u1]));

            void AddSide(BrepVertexId from, BrepVertexId to, double u, double v0, double v1, BrepVertexId? middle)
            {
                if (split is { } station && middle is { } vertex)
                {
                    loop.Add(boundary.LineUse(from, vertex, new(u, v0, 0), new(u, station.V, 0)));
                    from = vertex;
                    v0 = station.V;
                }
                loop.Add(boundary.LineUse(from, to, new(u, v0, 0), new(u, v1, 0)));
            }
        }

        void AddCap(double z, BrepEdgeId first, BrepEdgeId second, bool downward = false, bool reverseSecond = false)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var chart = Frame3d.Identity.Translate(new(0, 0, z));
            var bounds = Bounds2d.Empty;
            BrepEdgeUse[] loop = [Trim(first, false), Trim(second, reverseSecond)];
            if (downward)
                ReverseLoop(loop);
            var plane = downward ? new PlanarSurface3d(chart.Origin, chart.YAxis, chart.XAxis)
                : new PlanarSurface3d(chart.Origin, chart.XAxis, chart.YAxis);
            boundary.AddPlanarFace(plane, bounds, [loop]);

            BrepEdgeUse Trim(BrepEdgeId edge, bool reverse)
            {
                var trim = ProjectCurve(boundary.GetSplineEdge(edge), chart, downward);
                foreach (var point in trim.ControlPoints)
                    bounds = bounds.Include(new Point2d(point.X, point.Y));
                return new(edge, reverse, trim);
            }
        }
    }
}
