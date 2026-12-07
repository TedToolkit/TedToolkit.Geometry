namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateRoundEnvelopeSheet(BSplineSurface surface, IBrepFaceLabel? label)
    {
        var count = surface.ControlPointCountV;
        var first = surface.ControlPoints[..count];
        var last = surface.ControlPoints[^count..];
        var startTip = first.IndexOfAnyExcept(first[0]) < 0;
        var endTip = last.IndexOfAnyExcept(last[0]) < 0;
        return startTip || endTip ? CreateRoundTipSheet(surface, label, startTip, endTip) : CreateRectangularSplineSheet(surface, label);
    }

    private static Brep CreateRoundTipSheet(BSplineSurface surface, IBrepFaceLabel? label, bool startTip, bool endTip)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        Point3d a = new(u0, v0, 0), b = new(u1, v0, 0), c = new(u1, v1, 0), d = new(u0, v1, 0);
        var boundary = new SolidBoundary();
        var first = boundary.AddVertex(surface.Evaluate(u0, v0));
        var last = startTip ? first : boundary.AddVertex(surface.Evaluate(u0, v1));
        var firstEnd = boundary.AddVertex(surface.Evaluate(u1, v0));
        var secondEnd = endTip ? firstEnd : boundary.AddVertex(surface.Evaluate(u1, v1));
        var firstRail = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v0), first, firstEnd);
        var lastRail = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v1), last, secondEnd);
        var endCap = endTip ? new BrepTrim(null, firstEnd, false, new LineSegment3d(b, c))
            : Trim(boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u1), firstEnd, secondEnd), b, c, false);
        var startCap = startTip ? new BrepTrim(null, first, false, new LineSegment3d(d, a))
            : Trim(boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u0), first, last), a, d, true);
        boundary.AddTrimmedFace(surface,
            [Trim(firstRail, a, b, false), endCap, Trim(lastRail, d, c, true), startCap], label);
        return boundary.Build(closed: false);

        BrepTrim Trim(BrepEdgeId edge, Point3d start, Point3d end, bool reversed) =>
            new(edge, null, reversed, new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(boundary.GetEdge(edge).Interval));
    }

    internal static Brep CreateLinearRoundPerimeter(LinearRoundPerimeter perimeter)
    {
        var boundary = new SolidBoundary();
        var count = perimeter.Corners.Length;
        var planar = new List<BrepEdgeId>[perimeter.Planes.Length];
        for (var i = 0; i < planar.Length; i++)
            planar[i] = [];
        var top = new BrepVertexId[count];
        var vertical = new BrepVertexId[count];
        var bottom = new BrepVertexId[count];
        var beforeFeet = new BrepVertexId[count];
        var afterFeet = new BrepVertexId[count];
        var beforeCuts = new BrepTrim[count][];
        var afterCuts = new BrepTrim[count][];
        for (var i = 0; i < count; i++)
        {
            bottom[i] = boundary.AddVertex(perimeter.Bottom[i]);
            MakeCorner(i);
        }
        for (var i = 0; i < count; i++)
        {
            var next = (i + 1) % count;
            var previous = (i + count - 1) % count;
            var floor = AddLine(bottom[i], bottom[next]);
            planar[^1].Add(floor);
            planar[i].Add(floor);
            var rail = AddLine(top[i], top[next]);
            planar[^2].Add(rail);
            var outer = AddLine(vertical[i], bottom[i]);
            planar[i].Add(outer);
            planar[previous].Add(outer);
            if (perimeter.Rounds[i] is { } round)
                AddBand(i, next, round.Band, rail);
            else
                planar[i].Add(rail);
        }
        for (var i = 0; i < perimeter.Planes.Length; i++)
            AddPlanarRoundFace(boundary, planar[i], perimeter.Planes[i].Chart, perimeter.Planes[i].Bounds);
        return boundary.Build();

        void MakeCorner(int index)
        {
            var previous = (index + count - 1) % count;
            var before = perimeter.Rounds[previous];
            var after = perimeter.Rounds[index];
            beforeCuts[index] = [];
            afterCuts[index] = [];
            if (perimeter.Joins[index] is { } join)
            {
                top[index] = boundary.AddVertex(join.Edge.ControlPoints[^1]);
                var outside = join.Wider > 0 ? after!.Value.Band.Surface.Evaluate(0, 0) : before!.Value.Band.Surface.Evaluate(1, 0);
                vertical[index] = boundary.AddVertex(outside);
                var foot = join.Wider == 0 ? vertical[index] : boundary.AddVertex(join.Edge.ControlPoints[0]);
                beforeFeet[index] = join.Wider > 0 ? foot : vertical[index];
                afterFeet[index] = join.Wider < 0 ? foot : vertical[index];
                var edge = boundary.AddSplineEdge(join.Edge, foot, top[index]);
                BrepTrim first = new(edge, null, false, join.BeforeTrim);
                BrepTrim second = new(edge, null, false, join.AfterTrim);
                beforeCuts[index] = join.Wider < 0
                    ? [Cap(before!.Value.Band, 1, join.BeforeTrim.ControlPoints[0].X, vertical[index], foot, index), first]
                    : [first];
                afterCuts[index] = join.Wider > 0
                    ? [Cap(after!.Value.Band, 0, join.AfterTrim.ControlPoints[0].X, vertical[index], foot, previous), second]
                    : [second];
                return;
            }
            if (before is null && after is null)
            {
                top[index] = vertical[index] = boundary.AddVertex(perimeter.Corners[index]);
                return;
            }
            if (before is { EndRadius: 0 } || after is { StartRadius: 0 })
            {
                var tip = boundary.AddVertex(perimeter.Corners[index]);
                top[index] = vertical[index] = beforeFeet[index] = afterFeet[index] = tip;
                if (before.HasValue)
                    beforeCuts[index] = [TipTrim(tip, 1)];
                if (after.HasValue)
                    afterCuts[index] = [TipTrim(tip, 0)];
                return;
            }
            var station = before.HasValue ? 1d : 0d;
            var band = (before ?? after)!.Value.Band;
            var arc = band.Surface.CreateIsoCurveAtU(station);
            vertical[index] = boundary.AddVertex(arc.ControlPoints[0]);
            top[index] = boundary.AddVertex(arc.ControlPoints[^1]);
            beforeFeet[index] = afterFeet[index] = vertical[index];
            var cap = Cap(band, station, 1, vertical[index], top[index], before.HasValue ? index : previous);
            if (before.HasValue)
                beforeCuts[index] = [cap];
            else
                afterCuts[index] = [cap];
        }

        static BrepTrim TipTrim(BrepVertexId tip, double station) =>
            new(null, tip, false, new LineSegment3d(new(0, station, 0), new(1, station, 0)));

        BrepTrim Cap(RoundBand band, double station, double across, BrepVertexId from, BrepVertexId to, int side)
        {
            var interval = new ParameterInterval(0, across);
            var arc = band.Surface.CreateIsoCurveAtU(station);
            if (across < 1)
                arc = arc.Extract(interval);
            var edge = boundary.AddSplineEdge(arc, from, to);
            planar[side].Add(edge);
            var trim = new LineSegment3d(new(0, station, 0), new(across, station, 0)).ToBSplineCurve().Reparameterize(interval);
            return new(edge, null, false, trim);
        }

        void AddBand(int side, int next, RoundBand band, BrepEdgeId topRail)
        {
            var first = afterCuts[side];
            var last = beforeCuts[next];
            var outerRail = AddLine(afterFeet[side], beforeFeet[next]);
            planar[side].Add(outerRail);
            var startTop = EndOf(first[^1], true);
            var endTop = EndOf(last[^1], true);
            var startOuter = EndOf(first[0], false);
            var endOuter = EndOf(last[0], false);
            var edges = new List<BrepTrim>(first);
            edges.Add(new(topRail, null, false, RailTrim(startTop, endTop, 2)));
            for (var i = last.Length - 1; i >= 0; i--)
                edges.Add(last[i] with { IsReversed = true });
            edges.Add(new(outerRail, null, true, RailTrim(startOuter, endOuter, 0)));
            boundary.AddTrimmedFace(band.Surface.SwapUV(), edges.ToArray(), band.Label);

            ICurve3d RailTrim(Point3d from, Point3d to, int column)
            {
                var w0 = band.Surface.Weights[column];
                var w1 = band.Surface.Weights[3 + column];
                if (w0 == w1)
                    return new LineSegment3d(from, to);

                // The spatial rail uses chord fraction. Undo the projective
                // parameterization of the rational support's straight rail.
                var startWeight = (1 - from.Y) * w0 + from.Y * w1;
                var endWeight = (1 - to.Y) * w0 + to.Y * w1;
                return new BSplineCurve(1, [from, to], [0, 0, 1, 1], [endWeight, startWeight]);
            }

            Point3d EndOf(BrepTrim use, bool end)
            {
                var domain = use.Edge is { } edge ? boundary.GetEdge(edge).Interval :
                    new ParameterInterval(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd);
                return use.ParameterCurve.Evaluate(end ? domain.Max : domain.Min);
            }
        }

        BrepEdgeId AddLine(BrepVertexId from, BrepVertexId to) =>
            boundary.AddEdge(new LineSegment3d(boundary.GetPoint(from), boundary.GetPoint(to)), new(0, 1), from, to);
    }

    private static void AddPlanarRoundFace(SolidBoundary boundary, IReadOnlyList<BrepEdgeId> edges, Frame3d chart, Bounds2d bounds)
    {
        var loop = new BrepEdgeUse[edges.Count];
        var used = new bool[edges.Count];
        var first = boundary.Start(edges[0]);
        var current = first;
        var area = 0d;
        for (var i = 0; i < loop.Length; i++)
        {
            var next = -1;
            for (var j = 0; j < edges.Count; j++)
                if (!used[j] && (boundary.Start(edges[j]) == current || boundary.End(edges[j]) == current))
                {
                    next = j;
                    break;
                }
            if (next < 0)
                throw new ArithmeticException("A retained planar face has an open boundary.");
            used[next] = true;
            var edgeId = edges[next];
            var start = boundary.Start(edgeId);
            var end = boundary.End(edgeId);
            var reverse = start != current;
            current = reverse ? start : end;
            var a = Project(boundary.GetPoint(start));
            var b = Project(boundary.GetPoint(end));
            area += (reverse ? -1 : 1) * (a.X * b.Y - a.Y * b.X);
            var edge = boundary.GetEdge(edgeId);
            ICurve3d trim = edge.Curve is BSplineCurve spline ? ProjectCurve(spline, chart) : new LineSegment3d(a, b);
            loop[i] = new(edgeId, reverse, trim);
        }
        if (current != first || !double.IsFinite(area) || area == 0)
            throw new ArithmeticException("A retained planar face has no oriented area.");
        if (area < 0)
            ReverseLoop(loop);
        boundary.AddFace(CreatePlane(chart, bounds), loop);

        Point3d Project(Point3d point)
        {
            var uv = chart.DropToPlane(point);
            return new(uv.X, uv.Y, 0);
        }
    }
}
