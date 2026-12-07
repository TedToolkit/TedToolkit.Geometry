// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts periodic rim correspondence for manifold assembly and seam completion.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PeriodicBandDeparture(BrepFaceId Face, BrepEdgeId Rim, BrepEdgeId FarRim,
        Point3d OriginalContact, Point3d OriginalFar, BrepEdgeId OtherRim, BrepVertexId OtherContactVertex);

    private static (Brep Body, IReadOnlyList<PeriodicBandDeparture> Departures)? AlignPeriodicCapRims(Brep first, BrepFaceId firstCap,
        Brep second, BrepFaceId secondCap, double tolerance, CancellationToken cancellationToken)
    {
        if (ReadRims(first, firstCap) is not { } firstRims || ReadRims(second, secondCap) is not { } secondRims ||
            firstRims.Length != secondRims.Length)
            return null;
        var taken = new HashSet<int>();
        var departures = new List<PeriodicBandDeparture>();
        for (var i = 0; i < firstRims.Length; i++)
        {
            var targetEdge = first.GetEdge(firstRims[i]);
            var target = first.GetVertex(targetEdge.StartVertex!.Value).Point;
            var found = false;
            for (var j = i == 0 ? 0 : 1; j < (i == 0 ? 1 : secondRims.Length); j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (taken.Contains(j))
                    continue;
                var rim = secondRims[j];
                var edge = second.GetEdge(rim);
                if (FitRim(targetEdge, edge))
                {
                    taken.Add(j);
                    found = true;
                    break;
                }
                var radial = second.GetRadialEdgeUses(rim);
                if (radial.Length != 2 || radial[0].Face == radial[1].Face || radial[0].Face != secondCap && radial[1].Face != secondCap)
                    continue;
                var wall = radial[0].Face == secondCap ? radial[1].Face : radial[0].Face;
                if (second.ReadPeriodicBand(second.GetFace(wall), rim) is not { } band ||
                    FindInteriorRimParameter(edge, target, tolerance) is not { } parameter)
                    continue;
                var moved = TryRotateBandToward(second, wall, band, target, tolerance, cancellationToken);
                if (moved is null || !FitRim(targetEdge, moved.GetEdge(rim)))
                {
                    var u = GetBandParameter(band, edge.Interval, parameter);
                    var turned = band.Surface.MoveClosedUSeam(u);
                    moved = turned is null ? null : second.ReplacePeriodicBandSeam(wall, band, turned, cancellationToken);
                    if (moved is null || !FitRim(targetEdge, moved.GetEdge(rim)))
                        continue;
                }
                var far = band.FarRim.Edge;
                departures.Add(new(wall, rim, far, second.GetVertex(edge.StartVertex!.Value).Point,
                    second.GetVertex(second.GetEdge(far).StartVertex!.Value).Point, rim, edge.StartVertex.Value));
                second = moved;
                taken.Add(j);
                found = true;
                break;
            }
            if (!found)
                return null;
        }
        return departures.Count == 0 ? null : (second, departures);

        bool FitRim(BrepEdge firstEdge, BrepEdge otherEdge) =>
            ReadBooleanSpline(firstEdge.Curve, firstEdge.Interval) is { } a && ReadBooleanSpline(otherEdge.Curve, otherEdge.Interval) is { } b &&
            (a.FitsAlignedCurve(b, tolerance) || a.FitsAlignedCurve(b.Reverse(), tolerance));

        static BrepEdgeId[]? ReadRims(Brep body, BrepFaceId cap)
        {
            var loops = body.GetFace(cap).Loops;
            var rims = new BrepEdgeId[loops.Length];
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = body.GetLoop(loops[i]);
                if (loop.TrimCount != 1 || loop.GetTrim(0).Edge is not { } id)
                    return null;
                var edge = body.GetEdge(id);
                if (edge.StartVertex is null || edge.StartVertex != edge.EndVertex || edge.Curve is not BSplineCurve)
                    return null;
                rims[i] = id;
            }
            return rims;
        }
    }

    private static Brep? TryRotateBandToward(Brep body, BrepFaceId wall, PeriodicBand band, Point3d target, double tolerance,
        CancellationToken cancellationToken)
    {
        var support = band.Surface.RecognizeAnalyticSupport(0);
        var frame = support switch
        {
            CylinderSurface3d cylinder => cylinder.Frame,
            ConeSurface3d cone => cone.Frame,
            _ => (Frame3d?)null,
        };
        if (frame is not { } axis)
            return null;
        var b = band.Surface.ActiveSurfaceBounds;
        var start = band.Surface.Evaluate(b.U.Min, band.ContactRow == 0 ? b.V.Min : b.V.Max);
        return AlignPointsAroundAxis(axis, start, target, tolerance) is { } rotation
            ? body.ReplacePeriodicBandSeam(wall, band, band.Surface.Transform(rotation), cancellationToken) : null;
    }

    private static Transform3d? AlignPointsAroundAxis(Frame3d axis, Point3d source, Point3d target, double tolerance)
    {
        var a = source.OffsetFrom(axis.Origin);
        var z0 = a.Dot(axis.ZAxis);
        var other = target.OffsetFrom(axis.Origin);
        var z1 = other.Dot(axis.ZAxis);
        var from = a.Subtract(axis.ZAxis.Scale(z0));
        var to = other.Subtract(axis.ZAxis.Scale(z1));
        if (!(Math.Abs(z0 - z1) <= tolerance) || !(Math.Abs(from.Length - to.Length) <= tolerance) ||
            !from.TryNormalizeDirection(out var x) || !to.TryNormalizeDirection(out var y))
            return null;
        var angle = Math.Atan2(axis.ZAxis.Dot(x.Cross(y)), x.Dot(y));
        return Transform3d.Identity.Rotate(axis.Origin, axis.ZAxis, angle);
    }

    private static double GetBandParameter(PeriodicBand band, ParameterInterval interval, double parameter)
    {
        var t = (parameter - interval.Min) / interval.Length;
        return band.Surface.ActiveSurfaceBounds.U.Evaluate(band.ContactRim.Increases ? t : 1 - t);
    }

    internal static double? FindInteriorRimParameter(BrepEdge edge, Point3d point, double tolerance)
    {
        var interval = edge.Interval;
        if (edge.Curve is BSplineCurve spline)
            foreach (var knot in spline.Knots)
                if (interval.Min < knot && knot < interval.Max && spline.Evaluate(knot).OffsetFrom(point).Length <= tolerance * 1e-4)
                    return knot;
        var solutions = BrepCurveGeometry.SolvePoint(edge, point, new(CurvePointQuery.Intersect, tolerance));
        double? best = null;
        var gap = tolerance;
        foreach (var solution in solutions)
        {
            var parameter = solution.Parameters.Min;
            if (solution.IsRange || !(interval.Min < parameter && parameter < interval.Max))
                continue;
            var distance = edge.Curve.Evaluate(parameter).OffsetFrom(point).Length;
            if (!(distance <= gap))
                continue;
            gap = distance;
            best = parameter;
        }
        return best;
    }
}
