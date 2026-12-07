// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts loop encounters and crossing reduction in intersect/curve_class/{p1,p4}.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies a side of a curve encounter relative to one loop.</summary>
public enum BrepLoopCurveSide
{
    /// <summary>The curve is outside the loop or ends at the encounter on this side.</summary>
    Outside,
    /// <summary>The curve follows the loop boundary.</summary>
    Boundary,
    /// <summary>The curve is inside the loop.</summary>
    Inside,
}

/// <summary>Represents a curve encounter with the boundary of a single loop.</summary>
/// <param name="Parameter">The station in the curve's original parameterization.</param>
/// <param name="SurfaceParameters">The point in the face chart.</param>
/// <param name="Arrival">The interval just before the encounter.</param>
/// <param name="Departure">The interval just after the encounter.</param>
public readonly record struct BrepLoopCurveTouch(double Parameter, Point2d SurfaceParameters,
    BrepLoopCurveSide Arrival, BrepLoopCurveSide Departure);

/// <summary>Represents a change of side across one loop, possibly along a shared boundary run.</summary>
/// <param name="ArrivalParameter">The parameter where the curve arrives at the boundary.</param>
/// <param name="DepartureParameter">The parameter where the curve leaves the boundary. It can be smaller on a closed curve.</param>
/// <param name="EntersLoop">True for travel into the region enclosed by the loop.</param>
public readonly record struct BrepLoopCurveCrossing(double ArrivalParameter, double DepartureParameter, bool EntersLoop);

/// <summary>Represents the encounters and side changes for one authored trim loop.</summary>
public sealed class BrepFaceLoopCurveCrossings
{
    private readonly BrepLoopCurveTouch[] _touches;
    private readonly BrepLoopCurveCrossing[] _crossings;

    internal BrepFaceLoopCurveCrossings(BrepLoopId loop, BrepLoopCurveTouch[] touches, BrepLoopCurveCrossing[] crossings)
        => (Loop, _touches, _crossings) = (loop, touches, crossings);

    /// <summary>Gets the authored loop.</summary>
    public BrepLoopId Loop { get; }

    /// <summary>Gets encounters in the source parameter order, including same-side contacts.</summary>
    public ReadOnlySpan<BrepLoopCurveTouch> Touches => _touches;

    /// <summary>Gets side changes after collapsing shared boundary runs and removing same-side contacts.</summary>
    public ReadOnlySpan<BrepLoopCurveCrossing> Crossings => _crossings;
}

public sealed partial class Brep
{
    /// <summary>Finds where a curve in a face's UV chart meets and crosses each authored trim loop.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="trace">The curve on the face's current spline surface.</param>
    /// <param name="cancellationToken">Cancels the curve and trim queries.</param>
    /// <returns>The encounter and crossing results in the order of the face's loops.</returns>
    /// <remarks>Inside means inside each individual loop, including the enclosure of a hole loop.
    /// The trace chart limits the search. It joins the ends of a curve closed in UV and treats each
    /// side of a positional break separately.</remarks>
    /// <exception cref="ArgumentNullException">The trace is null.</exception>
    /// <exception cref="ArgumentException">The trace uses a different supporting surface.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">A trim or contact cannot be resolved at the available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepFaceLoopCurveCrossings[] ClassifyFaceLoopCrossings(BrepFaceId face, CurveOnSurface trace,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(trace);
        var entity = RequireFaceForQuery(face);
        if (!ReferenceEquals(entity.Surface, trace.Surface))
            throw new ArgumentException("The trace must use the face's current surface.", nameof(trace));
        cancellationToken.ThrowIfCancellationRequested();
        return new FaceUvRegion(this, entity).ClassifyLoopCrossings(entity.Loops, trace.ParameterCurve,
            trace.SurfaceDomain, cancellationToken);
    }
}

internal sealed partial class FaceUvRegion
{
    internal BrepFaceLoopCurveCrossings[] ClassifyLoopCrossings(ReadOnlySpan<BrepLoopId> ids, BSplineCurve curve,
        Bounds2d chart, CancellationToken cancellationToken)
    {
        var loops = new BrepFaceLoopCurveCrossings[ids.Length];
        var origin = curve.ControlPoints[0];
        var degenerate = true;
        foreach (var p in curve.ControlPoints[1..])
            degenerate &= p.X == origin.X && p.Y == origin.Y;

        for (var i = 0; i < loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (degenerate)
            {
                loops[i] = new(ids[i], [], []);
                continue;
            }
            var pieces = _loops[i].Pieces;
            var cuts = FindCurveCuts(curve, _loops.AsSpan(i, 1), out _, cancellationToken, chart);
            var touches = new List<BrepLoopCurveTouch>();
            var crossings = new List<BrepLoopCurveCrossing>();
            var from = 0;
            for (var to = 1; to < cuts.Length; to++)
            {
                if (to + 1 < cuts.Length && !curve.HasPointQueryBreak(cuts[to]))
                    continue;
                var closed = from == 0 && to + 1 == cuts.Length &&
                    ReadPoint(cuts[from], SplineKnotSide.Right).OffsetFrom(ReadPoint(cuts[to], SplineKnotSide.Left))
                        .Length <= _resolution;
                ReadComponent(pieces, cuts.AsSpan(from, to - from + 1), closed, touches, crossings);
                from = to;
            }
            loops[i] = new(ids[i], touches.ToArray(), crossings.ToArray());
        }
        return loops;

        Point2d ReadPoint(double t, SplineKnotSide side)
        {
            var p = curve.Evaluate(t, side);
            return new(p.X, p.Y);
        }

        BrepLoopCurveSide Classify(TrimPiece[] pieces, Point2d point, double chartSlack)
        {
            if (!chart.Contains(point, chartSlack))
                return BrepLoopCurveSide.Outside;
            var plane = new Plane3d(new(0, point.Y, 0), new(0, 1, 0));
            if (FindLoopWinding(pieces, point, plane, _resolution, _resolution, out var winding, out _, out _))
                return BrepLoopCurveSide.Boundary;
            return winding == 0 ? BrepLoopCurveSide.Outside : BrepLoopCurveSide.Inside;
        }

        void ReadComponent(TrimPiece[] pieces, ReadOnlySpan<double> sites, bool closed, List<BrepLoopCurveTouch> touches,
            List<BrepLoopCurveCrossing> crossings)
        {
            const BrepLoopCurveSide outside = BrepLoopCurveSide.Outside;
            var start = touches.Count;
            var arrival = closed ? ReadInterior(sites[^2], sites[^1]) : outside;
            for (var i = 0; i < sites.Length - (closed ? 1 : 0); i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var hasNext = i + 1 < sites.Length;
                var departure = hasNext ? ReadInterior(sites[i], sites[i + 1]) : outside;
                var point = ReadPoint(sites[i], hasNext ? SplineKnotSide.Right : SplineKnotSide.Left);
                if (Classify(pieces, point, _resolution) == BrepLoopCurveSide.Boundary)
                    touches.Add(new(sites[i], point, arrival, departure));
                arrival = departure;
            }
            AppendCrossings(touches, start, closed, crossings);

            BrepLoopCurveSide ReadInterior(double a, double b) =>
                Classify(pieces, ReadPoint(double.Lerp(a, b, .5), SplineKnotSide.Right), 0);
        }
    }

    private static void AppendCrossings(List<BrepLoopCurveTouch> touches, int start, bool closed,
        List<BrepLoopCurveCrossing> crossings)
    {
        const BrepLoopCurveSide boundary = BrepLoopCurveSide.Boundary;
        var count = touches.Count - start;
        var first = 0;
        while (closed && first < count && At(first).Arrival == boundary)
            first++;

        for (var i = first; i < first + count && first < count; i++)
        {
            var entry = At(i);
            var exit = entry;
            while (i + 1 < first + count && exit.Departure == boundary && At(i + 1).Arrival == boundary)
                exit = At(++i);
            if (entry.Arrival != boundary && exit.Departure != boundary && entry.Arrival != exit.Departure)
                crossings.Add(new(entry.Parameter, exit.Parameter, exit.Departure == BrepLoopCurveSide.Inside));
        }

        BrepLoopCurveTouch At(int index) => touches[start + index % count];
    }
}
