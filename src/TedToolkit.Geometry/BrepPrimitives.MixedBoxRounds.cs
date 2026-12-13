// Uses SolidCore's mitred Turn and spherical Ball corner geometry. See NOTICE.

using System.Numerics;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateMixedBoxRounds(Frame3d frame, Vector3d size, int[] roundedAxes, double[] radii, double tolerance,
        BSplineSurface? varyingRound = null, IBrepFaceLabel? varyingRoundLabel = null,
        SplineRoundEnd? varyingStart = null, SplineRoundEnd? varyingEnd = null, RadiusRoundChain? piecewiseRound = null)
    {
        Vector3d[] directions = [frame.XAxis, frame.YAxis, frame.ZAxis];
        double[] lengths = [size.X, size.Y, size.Z];
        var counts = Array.ConvertAll(roundedAxes, mask => BitOperations.PopCount((uint)mask));
        var boundary = new SolidBoundary();
        var vertices = new BrepVertexId[8, 3];
        var sections = new BrepEdgeId[8, 3];
        for (var corner = 0; corner < 8; corner++)
            AddCorner(corner);
        BrepVertexId[,]? chainVertices = null;
        BrepEdgeId?[,]? chainRails = null;
        if (piecewiseRound is { } initialChain)
        {
            var count = initialChain.Bands.Length;
            chainVertices = new BrepVertexId[count + 1, 2];
            for (var side = 0; side < 2; side++)
            {
                chainVertices[0, side] = vertices[0, side];
                chainVertices[count, side] = vertices[4, side];
            }
            for (var i = 1; i < count; i++)
            {
                var points = initialChain.Bands[i].Section(end: false).ControlPoints;
                chainVertices[i, 0] = boundary.AddVertex(points[0]);
                chainVertices[i, 1] = boundary.AddVertex(points[^1]);
            }
            chainRails = new BrepEdgeId?[count, 2];
            for (var i = 0; i < count; i++)
            {
                var band = initialChain.Bands[i];
                if (band.Surface.DegreeU == 1)
                    continue;
                for (var side = 0; side < 2; side++)
                {
                    var rail = band.Surface.CreateIsoCurveAtV(side).Extract(band.Stations);
                    chainRails[i, side] = boundary.AddSplineEdge(rail, chainVertices[i, side], chainVertices[i + 1, side]);
                }
            }
        }
        var clippedEnd = varyingStart.HasValue || varyingEnd.HasValue;
        BrepEdgeId[] curvedRails = varyingRound is { DegreeU: > 1 }
            ? [boundary.AddSplineEdge(VaryingRail(0), vertices[0, 0], vertices[4, 0]),
               boundary.AddSplineEdge(VaryingRail(1), vertices[0, 1], vertices[4, 1])]
            : [];

        for (var axis = 0; axis < 3; axis++)
        {
            var bit = 1 << axis;
            for (var low = 0; low < 8; low++)
            {
                var high = low | bit;
                if (low == high)
                    continue;
                var selected = (roundedAxes[low] & bit) != 0;
                var inset = selected ? (counts[low] >= 2 ? radii[low] : 0) + (counts[high] >= 2 ? radii[high] : 0)
                    : radii[low] + radii[high];
                // At opposite mitres the inset is the sum of the two section coordinates.
                // On a quarter circle that sum reaches one radius at its endpoints.
                if (selected && counts[low] == 2 && counts[high] == 2 && roundedAxes[low] != roundedAxes[high])
                    inset = radii[low];
                if (!(lengths[axis] - inset > tolerance))
                    throw new ArithmeticException("The rounds leave no positive span on a box edge.");
                if (selected)
                    AddRoundWall(low, high, axis);
            }
            AddPlanarSide(axis, upper: false);
            AddPlanarSide(axis, upper: true);
        }
        return boundary.Build();

        BSplineCurve VaryingRail(double across)
        {
            var rail = varyingRound!.CreateIsoCurveAtV(across);
            return clippedEnd ? rail.Extract(new(0, size.Z)) : rail;
        }

        bool IsRounded(int corner, int axis) => (roundedAxes[corner] & (1 << axis)) != 0;

        bool IsTaperTip(int corner) => piecewiseRound is not null && radii[corner] == 0 && corner is 0 or 4;

        Point3d Inset(int corner, int offsetAxes = 0) => frame.ToWorld(new Point3d(
            CoordinateAt(corner, 0, (offsetAxes & 1) == 0 ? 0 : radii[corner]),
            CoordinateAt(corner, 1, (offsetAxes & 2) == 0 ? 0 : radii[corner]),
            CoordinateAt(corner, 2, (offsetAxes & 4) == 0 ? 0 : radii[corner])));

        double CoordinateAt(int corner, int axis, double inset = 0) =>
            (corner & (1 << axis)) == 0 ? inset : lengths[axis] - inset;

        Vector3d Outward(int corner, int axis) =>
            (corner & (1 << axis)) == 0 ? directions[axis].Scale(-1) : directions[axis];

        (BSplineCurve Curve, Frame3d AxisFrame, int Start, int End) Quarter(int corner, int axis)
        {
            var start = (axis + 1) % 3;
            var end = (axis + 2) % 3;
            if (Outward(corner, start).Cross(Outward(corner, end)).Dot(directions[axis]) < 0)
                (start, end) = (end, start);
            if (!Frame3d.TryCreateFromStep(Inset(corner, 7 ^ (1 << axis)), directions[axis], Outward(corner, start), out var chart))
                throw new ArithmeticException("The box round section is degenerate.");
            return (new CircularArc3d(new(chart, radii[corner]), 0, Math.PI / 2).ToBSplineCurve(), chart, start, end);
        }

        void AddCorner(int corner)
        {
            var mask = roundedAxes[corner];
            switch (IsTaperTip(corner) ? 0 : counts[corner])
            {
                case 0:
                    var vertex = boundary.AddVertex(Inset(corner));
                    vertices[corner, 0] = vertices[corner, 1] = vertices[corner, 2] = vertex;
                    break;
                case 1:
                    var axis = BitOperations.TrailingZeroCount((uint)mask);
                    // A varying round is supplied only for the edge along the frame's Z axis at X = Y = 0.
                    var upper = (corner & 4) != 0;
                    if (piecewiseRound is not null || varyingRound is not null)
                    {
                        var trimmed = upper ? varyingEnd : varyingStart;
                        var section = piecewiseRound is { } chain
                            ? chain.Bands[upper ? ^1 : 0].Section(upper)
                            : trimmed?.Edge ?? varyingRound!.CreateIsoCurveAtU(upper ? varyingRound.DomainU.End : varyingRound.DomainU.Start);
                        vertices[corner, 0] = boundary.AddVertex(section.ControlPoints[0]);
                        vertices[corner, 1] = boundary.AddVertex(section.ControlPoints[^1]);
                        sections[corner, axis] = boundary.AddSplineEdge(section, vertices[corner, 0], vertices[corner, 1]);
                        break;
                    }
                    var (arc, _, start, end) = Quarter(corner, axis);
                    vertices[corner, start] = boundary.AddVertex(Inset(corner, 1 << end));
                    vertices[corner, end] = boundary.AddVertex(Inset(corner, 1 << start));
                    sections[corner, axis] = boundary.AddSplineEdge(arc, vertices[corner, start], vertices[corner, end]);
                    break;
                case 2:
                    var common = BitOperations.TrailingZeroCount((uint)(7 ^ mask));
                    var first = BitOperations.TrailingZeroCount((uint)mask);
                    var second = 3 - common - first;
                    var edge = boundary.AddVertex(Inset(corner, 1 << common));
                    vertices[corner, common] = boundary.AddVertex(Inset(corner, mask));
                    vertices[corner, first] = vertices[corner, second] = edge;
                    var (profile, _, from, to) = Quarter(corner, first);
                    var origin = Inset(corner);
                    var along = Outward(corner, first).Scale(-1);
                    var measuring = Outward(corner, second).Scale(-1);
                    // The diagonal plane equates the distances along the two rounded source edges.
                    // This clamped quarter has one interior control. Its two projected ends are
                    // the already constructed rail contacts. Use the same points in both curves.
                    var middle = profile.ControlPoints[1];
                    var ellipse = new BSplineCurve(profile.Degree,
                        [boundary.GetPoint(vertices[corner, from]), middle.Along(along, middle.OffsetFrom(origin).Dot(measuring)),
                         boundary.GetPoint(vertices[corner, to])], profile.Knots, profile.Weights);
                    sections[corner, first] = sections[corner, second] = boundary.AddSplineEdge(ellipse, vertices[corner, from], vertices[corner, to]);
                    break;
                case 3:
                    AddBall(corner);
                    break;
            }
        }

        void AddBall(int corner)
        {
            var center = Inset(corner, 7);
            var radius = radii[corner];
            if (!BSplineSurface.TryCreateSphericalTriangle(center, radius, Outward(corner, 2), Outward(corner, 0), Outward(corner, 1), out var ball) ||
                !TryReadSphericalTriangleOrientation(ball, center, out var inward))
                throw new ArithmeticException("The spherical corner is degenerate.");

            // Convert the stereographic radial parameter to the quarter-circle parameter.
            // Substituting v = w t / (1 - t + w t) scales the Bernstein row weights by w^j.
            var weights = ball.Weights.ToArray();
            var w = Math.Sqrt(.5);
            for (var i = 0; i < weights.Length; i += 3)
            {
                weights[i + 1] *= w;
                weights[i + 2] *= .5;
            }
            ball = new(ball.DegreeU, ball.DegreeV, ball.ControlPoints, ball.KnotsU, ball.KnotsV, weights);
            for (var axis = 0; axis < 3; axis++)
                vertices[corner, axis] = boundary.AddVertex(Inset(corner, 7 ^ (1 << axis)));
            var start = inward ? 1 : 0;
            var end = 1 - start;
            var arcs = AddSphericalTriangleFace(boundary, inward ? ball.ReverseU() : ball, new(center, radius),
                vertices[corner, 2], vertices[corner, start], vertices[corner, end], poleAtEnd: false);
            sections[corner, start] = arcs.Last;
            sections[corner, end] = arcs.First;
            sections[corner, 2] = arcs.Opposite;
        }

        void AddRoundWall(int low, int high, int axis)
        {
            if (piecewiseRound is { } chain && chainVertices is not null)
            {
                AddRadiusChainWalls(chain, chainVertices,
                    IsTaperTip(low) ? null : sections[low, axis], IsTaperTip(high) ? null : sections[high, axis]);
                return;
            }
            if (varyingRound is not null)
            {
                var swept = varyingRound.SwapUV();
                var (lo, hi) = clippedEnd ? (0d, size.Z) : swept.DomainV;
                Point3d uvA = new(0, lo, 0), uvB = new(1, lo, 0), uvC = new(1, hi, 0), uvD = new(0, hi, 0);
                var range = new ParameterInterval(lo, hi);
                var right = curvedRails.Length == 0 ? boundary.LineUse(vertices[low, 1], vertices[high, 1], uvB, uvC)
                    : new BrepEdgeUse(curvedRails[1], false, new LineSegment3d(uvB, uvC).ToBSplineCurve().Reparameterize(range));
                var left = curvedRails.Length == 0 ? boundary.LineUse(vertices[high, 0], vertices[low, 0], uvD, uvA)
                    : new BrepEdgeUse(curvedRails[0], true, new LineSegment3d(uvA, uvD).ToBSplineCurve().Reparameterize(range));
                boundary.AddLabeledFace(swept, varyingRoundLabel,
                    [new(sections[low, axis], false, varyingStart?.Trim ?? (ICurve3d)new LineSegment3d(uvA, uvB)),
                     right,
                     new(sections[high, axis], true, varyingEnd?.Trim ?? (ICurve3d)new LineSegment3d(uvD, uvC)),
                     left]);
                return;
            }
            var (profile, chart, start, end) = Quarter(low, axis);
            var wall = BSplineSurface.CreateParameterizedExtrusion(profile, directions[axis], new(0, lengths[axis]));
            Point3d a = new(0, EndCoordinate(low, start), 0), b = new(1, EndCoordinate(low, end), 0);
            Point3d c = new(1, EndCoordinate(high, end), 0), d = new(0, EndCoordinate(high, start), 0);
            boundary.AddLabeledFace(wall, new CylinderFaceLabel(chart, radii[low]),
                [SectionUse(low, false), boundary.LineUse(vertices[low, end], vertices[high, end], b, c),
                 SectionUse(high, true), boundary.LineUse(vertices[high, start], vertices[low, start], d, a)]);

            double EndCoordinate(int corner, int face) => CoordinateAt(corner, axis,
                counts[corner] == 3 || counts[corner] == 2 && !IsRounded(corner, face) ? radii[corner] : 0);

            BrepEdgeUse SectionUse(int corner, bool upper)
            {
                var edge = sections[corner, axis];
                var forward = boundary.Start(edge) == vertices[corner, start];
                var from = forward ? start : end;
                var to = forward ? end : start;
                var u0 = forward ? 0d : 1d;
                ICurve3d uv = counts[corner] == 2
                    ? CreateBoxMitreTrim(boundary.GetSplineEdge(edge), u0, EndCoordinate(corner, from), CoordinateAt(corner, axis), EndCoordinate(corner, to))
                    : new LineSegment3d(new(u0, EndCoordinate(corner, from), 0), new(1 - u0, EndCoordinate(corner, to), 0));
                return new(edge, forward == upper, uv);
            }
        }

        void AddRadiusChainWalls(RadiusRoundChain chain, BrepVertexId[,] nodes, BrepEdgeId? first, BrepEdgeId? last)
        {
            var start = first;
            for (var i = 0; i < chain.Bands.Length; i++)
            {
                var band = chain.Bands[i];
                var end = i == chain.Bands.Length - 1 ? last :
                    boundary.AddSplineEdge(band.Section(end: true), nodes[i + 1, 0], nodes[i + 1, 1]);
                boundary.AddTrimmedFace(band.Surface.SwapUV(),
                    [new(start, start.HasValue ? null : nodes[i, 0], false, band.SectionTrim(end: false)),
                     new(Rail(i, 1, false)),
                     new(end, end.HasValue ? null : nodes[i + 1, 0], true, band.SectionTrim(end: true)),
                     new(Rail(i, 0, true))], band.Label);
                start = end;
                if (i >= chain.Zones.Length || chain.Zones[i] is not { } zone)
                    continue;
                start = boundary.AddSplineEdge(chain.Bands[i + 1].Section(end: false), nodes[i + 1, 0], nodes[i + 1, 1]);
                Point3d a = default, b = new(1, 0, 0), c = new(1, 1, 0), d = new(0, 1, 0);
                boundary.AddTrimmedFace(zone.Surface.SwapUV(),
                    [new(end, null, false, new LineSegment3d(a, b)), new(null, nodes[i + 1, 1], false, new LineSegment3d(b, c)),
                     new(start, null, true, new LineSegment3d(d, c)), new(null, nodes[i + 1, 0], false, new LineSegment3d(d, a))], zone.Label);
            }

            BrepEdgeUse Rail(int index, int side, bool reverse)
            {
                var interval = chain.Bands[index].Stations;
                Point3d a = new(side, interval.Min, 0), b = new(side, interval.Max, 0);
                if (chainRails![index, side] is { } existing)
                    return new(existing, reverse, new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(interval));
                return reverse ? boundary.LineUse(nodes[index + 1, side], nodes[index, side], b, a) :
                    boundary.LineUse(nodes[index, side], nodes[index + 1, side], a, b);
            }
        }

        void AddPlanarSide(int normal, bool upper)
        {
            var u = (normal + (upper ? 1 : 2)) % 3;
            var v = (normal + (upper ? 2 : 1)) % 3;
            var at = upper ? 1 << normal : 0;
            var chart = MakeFrame(Inset(at), directions[u], directions[v]);
            var domain = new Bounds2d(0, 0, lengths[u], lengths[v]);
            var roundoff = Math.Min(tolerance / 8, 64 * (Math.BitIncrement(1d) - 1) *
                (size.Length + chart.Origin.MaximumMagnitude));
            Span<int> corners = [at, at | (1 << u), at | (1 << u) | (1 << v), at | (1 << v)];
            var trims = new List<BrepEdgeUse>(8);
            for (var i = 0; i < 4; i++)
            {
                var from = corners[i];
                var to = corners[(i + 1) % 4];
                var side = i % 2 == 0 ? u : v;
                var start = SideVertex(from, side);
                var end = SideVertex(to, side);
                if (chainVertices is not null && side == 2 && (from | to) == 4)
                {
                    var count = chainVertices.GetLength(0) - 1;
                    var index = from == 0 ? 0 : count;
                    var step = from == 0 ? 1 : -1;
                    for (var j = 0; j < count; j++, index += step)
                    {
                        var a = chainVertices[index, normal];
                        var b = chainVertices[index + step, normal];
                        if (chainRails![Math.Min(index, index + step), normal] is { } curve)
                            trims.Add(new(curve, step < 0, ProjectTrim(boundary.GetSplineEdge(curve))));
                        else
                            trims.Add(boundary.LineUse(a, b, Parameters(a), Parameters(b)));
                    }
                }
                else if (curvedRails.Length > 0 && side == 2 && (from | to) == 4)
                {
                    var edge = curvedRails[normal];
                    trims.Add(new(edge, boundary.Start(edge) != start, ProjectTrim(boundary.GetSplineEdge(edge))));
                }
                else
                {
                    trims.Add(boundary.LineUse(start, end, Parameters(start), Parameters(end)));
                }
                if (counts[to] == 1 && IsRounded(to, normal) && !IsTaperTip(to))
                {
                    var section = sections[to, normal];
                    trims.Add(new(section, boundary.Start(section) != end, ProjectTrim(boundary.GetSplineEdge(section))));
                }
            }
            boundary.AddFace(CreatePlane(chart, domain), trims.ToArray());

            Point3d Parameters(BrepVertexId vertex) => ProjectPoint(boundary.GetPoint(vertex));

            BSplineCurve ProjectTrim(BSplineCurve curve) => new(curve.Degree,
                Array.ConvertAll(curve.ControlPoints.ToArray(), ProjectPoint), curve.Knots, curve.Weights);

            Point3d ProjectPoint(Point3d point)
            {
                var uv = chart.DropToPlane(point);
                return new(domain.U.Snap(uv.X, roundoff), domain.V.Snap(uv.Y, roundoff), 0);
            }

            BrepVertexId SideVertex(int corner, int edgeAxis)
            {
                if (IsRounded(corner, edgeAxis) || counts[corner] == 0)
                    return vertices[corner, normal];
                if (counts[corner] == 1)
                    return vertices[corner, 3 - edgeAxis - BitOperations.TrailingZeroCount((uint)roundedAxes[corner])];
                return vertices[corner, (edgeAxis + 1) % 3];
            }
        }
    }

    private static BSplineCurve CreateBoxMitreTrim(BSplineCurve section, double startU, double startV, double middleV, double endV)
    {
        // Elevate V's homogeneous coordinates to cubic. For U=t the numerator is tW,
        // where W is the quadratic section weight. Reverse U when the edge is reversed.
        var weights = section.Weights;
        if (weights.Length != 3)
            throw new ArithmeticException("The mitre does not have a quadratic conic section.");
        var w0 = weights[0];
        var w1 = weights[1];
        var w2 = weights[2];
        var d1 = w0 + 2 * w1;
        var d2 = 2 * w1 + w2;
        var u1 = w0 / d1;
        var u2 = 2 * w1 / d2;
        // A constant V coefficient stays on its exact chart level after degree elevation.
        var v1 = startV == middleV ? startV : (w0 * startV + 2 * w1 * middleV) / d1;
        var v2 = middleV == endV ? endV : (2 * w1 * middleV + w2 * endV) / d2;
        ReadOnlySpan<Point3d> controls =
        [
            new(startU, startV, 0),
            new(startU == 0 ? u1 : 1 - u1, v1, 0),
            new(startU == 0 ? u2 : 1 - u2, v2, 0),
            new(1 - startU, endV, 0),
        ];
        return new(3, controls, [0, 0, 0, 0, 1, 1, 1, 1], [w0, d1 / 3, d2 / 3, w2]);
    }
}

internal readonly record struct SplineRoundEnd(BSplineCurve Edge, BSplineCurve Trim);
