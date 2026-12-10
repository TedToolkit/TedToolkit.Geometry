// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;
using static TedToolkit.Geometry.DegenerateSheetRoundGeometry;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryAssembleDegenerateSheetRound(DegenerateSheetStock stock, double joinLimit, double fitLimit,
        CancellationToken token, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        var railStations = DegenerateRoundStations(0, 1, 48);
        var apexStations = DegenerateRoundStations(0, 1, 24);
        var roundStations = railStations.Concat(DegenerateRoundStations(1, EndStation, 6).Skip(1)).ToArray();
        var localRound = BuildDegenerateRoundForm(roundStations, token);
        var fitRoom = (fitLimit - 4 * stock.CoordinateAllowance) / stock.Scale;
        if (!(fitRoom > 0) || !DegenerateSheetRoundFormCertificate.TryCertify(localRound, fitRoom, out _, token))
            return false;
        var round = new BSplineSurface(localRound.DegreeU, localRound.DegreeV,
            Array.ConvertAll(localRound.ControlPoints.ToArray(), stock.Place), localRound.KnotsU, localRound.KnotsV, localRound.Weights);

        var apexSection = At(1);
        var apexMid = ReadCap(0);
        var westClock = apexSection.Q;
        var northClock = apexMid.Point.Y / 5;
        var eastClock = 1 - westClock;
        var vertices = _vertices.ToList();
        vertices[stock.Apex.Index] = vertices[stock.Apex.Index] with { Point = _edges[stock.North.Index].Curve.Evaluate(northClock) };
        var westMate = AddMate(stock.West, westClock);
        var eastMate = AddMate(stock.East, eastClock);

        var edges = _edges.ToList();
        var leftRail = stock.Guide;
        var rightRail = new BrepEdgeId(edges.Count);
        var leftApex = new BrepEdgeId(edges.Count + 1);
        var rightApex = new BrepEdgeId(edges.Count + 2);
        Clip(stock.West, new(0, westClock), edges[stock.West.Index].StartVertex!.Value, westMate);
        Clip(stock.North, new(northClock, 1), stock.Apex, edges[stock.North.Index].EndVertex!.Value);
        Clip(stock.East, new(eastClock, 1), eastMate, edges[stock.East.Index].EndVertex!.Value);
        edges[leftRail.Index] = Insert(round.CreateIsoCurveAtV(1).Extract(new(0, 1)), stock.RunOut, westMate);
        edges.Add(Insert(round.CreateIsoCurveAtV(0).Extract(new(0, 1)), stock.RunOut, eastMate));
        edges.Add(Insert(FitDegenerateRoundCurve(apexStations, t => DegenerateSheetRoundGeometry.Mirror(ReadCap(t).Point), token, stock),
            stock.Apex, westMate));
        edges.Add(Insert(FitDegenerateRoundCurve(apexStations, t => ReadCap(t).Point, token, stock), stock.Apex, eastMate));

        var leftSouth = FitDegenerateRoundCurve(railStations, t => new(At(t).Q, t, 0), token);
        var rightSouth = FitDegenerateRoundCurve(railStations, t => new(1 - At(t).Q, t, 0), token);
        var leftNorth = FitDegenerateRoundCurve(apexStations, t => ReadCap(t).LeftUv, token);
        var rightNorth = FitDegenerateRoundCurve(apexStations, t => ReadCap(t).RightUv, token);
        var rightOnRound = FitDegenerateRoundCurve(apexStations, t => ReadCap(t).RoundUv, token);
        var leftOnRound = FitDegenerateRoundCurve(apexStations, t =>
        {
            var uv = ReadCap(t).RoundUv;
            return new(uv.X, 1 - uv.Y, 0);
        }, token);
        if (!InRoundChart(rightOnRound, 0) || !InRoundChart(leftOnRound, 1))
            return false;

        // Copy the four original faces and eight lamina edges. Only the guide and its three apex-adjacent
        // edge intervals are replaced or clipped. All clipping keeps the original curve and parameter clock.
        var loops = _loops.ToList();
        for (var i = 0; i < stock.Faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = GetFace(stock.Faces[i]).Loops[0];
            var loop = GetLoop(id);
            var trims = new List<BrepTrim>();
            for (var t = 0; t < loop.TrimCount; t++)
            {
                var trim = loop.GetTrim(t);
                var next = loop.GetTrim((t + 1) % loop.TrimCount);
                if (trim.Edge is not { } edge || next.Edge is not { } nextEdge)
                    return false;
                if (edge == stock.Guide)
                {
                    if (i == 0)
                        trims.Add(trim with { Edge = leftRail, ParameterCurve = leftSouth });
                    else if (i == 2)
                        trims.Add(trim with { Edge = rightRail, ParameterCurve = rightSouth });
                    else
                        return false;
                }
                else if (edge == stock.West || edge == stock.North || edge == stock.East)
                {
                    var pcurve = trim.ParameterCurve;
                    while (pcurve is BoundedUvCurve withRange)
                        pcurve = withRange.Source;
                    trims.Add(trim with { ParameterCurve = new BoundedUvCurve(pcurve, edges[edge.Index].Interval) });
                }
                else
                    trims.Add(trim);
                if (i == 1 && Adjacent(edge, nextEdge, stock.West, stock.North))
                    trims.Add(new(leftApex, null, edge == stock.West, leftNorth));
                if (i == 3 && Adjacent(edge, nextEdge, stock.East, stock.North))
                    trims.Add(new(rightApex, null, edge == stock.East, rightNorth));
            }
            loops[id.Index] = new(trims.ToArray());
        }
        var roundLoop = new BrepLoopId(loops.Count);
        BrepTrim[] roundTrims =
        [
            new(rightRail, null, false, new LineSegment3d(new(0, 0, 0), new(1, 0, 0))),
            new(rightApex, null, true, rightOnRound),
            new(leftApex, null, false, leftOnRound),
            new(leftRail, null, true, new LineSegment3d(new(0, 1, 0), new(1, 1, 0))),
            new(null, stock.RunOut, false, new LineSegment3d(new(0, 1, 0), new(0, 0, 0))),
        ];
        bool? primary = null;
        foreach (var trim in roundTrims)
        {
            if (trim.Edge is null)
                continue;
            if (FindRoundSide(trim) is not { } required || primary is { } selected && selected != required)
                return false;
            primary = required;
        }
        if (primary is not { } reversed)
            return false;
        loops.Add(new(roundTrims));
        var made = new BrepFaceId(_faces.Length);
        var face = new BrepFace(round, [roundLoop], firstSideIsReversed: reversed).WithTolerance(joinLimit);
        var original = _shells[0];
        var body = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), [.. _faces, face],
            [new(original.Region, [.. original.Faces, new(made, reversed), new(made, !reversed)])], _regions, Tolerance);
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (5, 15, 11) || !body.IsOrientedSheet)
            return false;
        foreach (var id in stock.Lamina)
            if (GetRadialEdgeUses(id) is not [var source] || body.GetRadialEdgeUses(id) is not [var result] ||
                source.Face != result.Face || source.LoopIndex != result.LoopIndex || source.IsUpper != result.IsUpper ||
                !ReferenceEquals(ReadTrim(this, source).ParameterCurve, ReadTrim(body, result).ParameterCurve))
                return false;
        foreach (var id in new[] { leftRail, rightRail, leftApex, rightApex })
            if (!body.TryBoundEdgeTrimGap(id, joinLimit, out var upper, token) || upper > joinLimit)
                return false;
        rounded = body;
        roundFace = made;
        return true;

        bool? FindRoundSide(BrepTrim roundTrim)
        {
            bool? side = null;
            foreach (var id in stock.Faces)
            {
                var retained = GetFace(id);
                var loop = loops[retained.Loops[0].Index];
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var occurrence = loop.GetTrim(i);
                    if (occurrence.Edge != roundTrim.Edge)
                        continue;
                    if (side.HasValue)
                        return null;
                    // Primary sides must walk the common edge in opposite intrinsic directions.
                    var retainedAgainst = occurrence.IsReversed != retained.FirstSideIsReversed;
                    side = roundTrim.IsReversed == retainedAgainst;
                }
            }
            return side;
        }

        static BrepTrim ReadTrim(Brep owner, BrepEdgeUseReference use) =>
            owner.GetLoop(owner.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

        bool InRoundChart(BSplineCurve pcurve, int side)
        {
            if (pcurve.ControlPoints[0].Y != .5 || pcurve.ControlPoints[^1] != new Point3d(1, side, 0))
                return false;
            foreach (var uv in pcurve.ControlPoints)
                if (!(uv.X >= 1 && uv.X <= EndStation && uv.Y >= 0 && uv.Y <= 1 && uv.Z == 0))
                    return false;
            return true;
        }

        static bool Adjacent(BrepEdgeId a, BrepEdgeId b, BrepEdgeId x, BrepEdgeId y) => (a, b) == (x, y) || (a, b) == (y, x);
        BrepEdge Insert(BSplineCurve curve, BrepVertexId start, BrepVertexId end) => new(curve, new(0, 1), start, end) { Tolerance = joinLimit };

        BrepVertexId AddMate(BrepEdgeId edge, double parameter)
        {
            var mate = new BrepVertexId(vertices.Count);
            vertices.Add(new(GetEdge(edge).Curve.Evaluate(parameter)) { Tolerance = Tolerance });
            return mate;
        }

        void Clip(BrepEdgeId id, ParameterInterval interval, BrepVertexId start, BrepVertexId end)
        {
            var original = edges[id.Index];
            edges[id.Index] = (original with { Interval = interval, StartVertex = start, EndVertex = end })
                .WithNativeCarrier(original.IsNativeBareLine, original.NativeLineBasis);
        }
    }

    private static BSplineSurface BuildDegenerateRoundForm(double[] stations, CancellationToken token)
    {
        var controls = new DegenerateRoundControl[(3 * (stations.Length - 1) + 1) * 3];
        for (var row = 0; row < 3; row++)
        {
            token.ThrowIfCancellationRequested();
            var column = row;
            var controlsAtColumn = FitDegenerateRoundCubics(stations, t =>
            {
                var section = At(t);
                return column switch
                {
                    0 => DegenerateRoundControl.From(section.RightContact, 1),
                    1 => DegenerateRoundControl.From(section.MiddleControl, section.Weight),
                    _ => DegenerateRoundControl.From(section.LeftContact, 1),
                };
            }, token);
            for (var i = 0; i < controlsAtColumn.Length; i++)
                controls[3 * i + row] = controlsAtColumn[i];
        }
        return new(3, 2, Array.ConvertAll(controls, h => h.Point), DegenerateRoundKnots(stations), [0, 0, 0, 1, 1, 1], Array.ConvertAll(controls, h => h.Weight));
    }

    private static BSplineCurve FitDegenerateRoundCurve(double[] stations, Func<double, Point3d> evaluate, CancellationToken token,
        DegenerateSheetStock? stock = null)
    {
        var controls = FitDegenerateRoundCubics(stations, t => DegenerateRoundControl.From(evaluate(t), 1), token);
        return new(3, Array.ConvertAll(controls, h => stock is null ? h.Point : stock.Place(h.Point)), DegenerateRoundKnots(stations));
    }

    private static DegenerateRoundControl[] FitDegenerateRoundCubics(double[] stations, Func<double, DegenerateRoundControl> sample, CancellationToken token)
    {
        const double step = 2e-5;
        var values = Array.ConvertAll(stations, t => sample(t));
        var slopes = Array.ConvertAll(stations, t =>
        {
            token.ThrowIfCancellationRequested();
            if (t - step < stations[0])
                return (sample(t) * -3 + sample(t + step) * 4 + sample(t + 2 * step) * -1) * (1 / (2 * step));
            if (t + step > stations[^1])
                return (sample(t) * 3 + sample(t - step) * -4 + sample(t - 2 * step)) * (1 / (2 * step));
            return (sample(t + step) + sample(t - step) * -1) * (1 / (2 * step));
        });
        var controls = new DegenerateRoundControl[3 * (stations.Length - 1) + 1];
        for (var i = 0; i < stations.Length - 1; i++)
        {
            var third = (stations[i + 1] - stations[i]) / 3;
            controls[3 * i] = values[i];
            controls[3 * i + 1] = values[i] + slopes[i] * third;
            controls[3 * i + 2] = values[i + 1] + slopes[i + 1] * -third;
        }
        controls[^1] = values[^1];
        return controls;
    }

    private static double[] DegenerateRoundKnots(double[] parameters) => [parameters[0], .. parameters.SelectMany(t => new[] { t, t, t }), parameters[^1]];
    private static double[] DegenerateRoundStations(double start, double end, int count) => Enumerable.Range(0, count + 1)
        .Select(i => double.Lerp(start, end, i / (double)count)).ToArray();

    private readonly record struct DegenerateRoundControl(double X, double Y, double Z, double Weight)
    {
        public Point3d Point => new(X / Weight, Y / Weight, Z / Weight);
        public static DegenerateRoundControl From(Point3d point, double weight) => new(point.X * weight, point.Y * weight, point.Z * weight, weight);
        public static DegenerateRoundControl operator +(DegenerateRoundControl a, DegenerateRoundControl b) =>
            new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.Weight + b.Weight);
        public static DegenerateRoundControl operator *(DegenerateRoundControl h, double s) => new(h.X * s, h.Y * s, h.Z * s, h.Weight * s);
    }
}
