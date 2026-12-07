// Adapts SolidCore's fillet_variable_radius_closes_onto_vertex regression. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryRoundPlanarTaper(Brep body, BrepEdgeId selected, ReadOnlySpan<RadiusBezierSpan> sourceLaw,
        double maximumRadius, double tolerance, [NotNullWhen(true)] out Brep? rounded)
    {
        var bothTips = sourceLaw[0].Law.Start == 0 && sourceLaw[^1].Law.End == 0;
        var reversed = sourceLaw[0].Law.Start == 0 && !bothTips;
        var law = reversed ? ReverseTaperLaw(sourceLaw) : sourceLaw.ToArray();
        var wideRate = bothTips ? 0 : law[0].Derivative.Start;
        return TryRoundPlanarTaper(body, selected, reversed, bothTips, wideRate, maximumRadius, tolerance, Fit, out rounded);

        BSplineSurface? Fit(RadiusLawFrame frame, double fitTolerance)
        {
            var spans = law;
            if (wideRate > 0)
            {
                if (!TryContinueRadius(spans[0], frame.Length, double.PositiveInfinity, fitTolerance, true,
                        out var extension, frame.Opening))
                    return null;
                if (extension is { } first)
                    spans = [first, .. spans];
            }
            return new CubicEnvelopeFit(frame.Origin, frame.Axis, frame.FirstRail, frame.SecondRail, frame.Opening, fitTolerance)
                .TryBuild(spans, frame.Length, out var patch) ? patch.Surface : null;
        }
    }

    private static bool TryRoundPlanarTaper(Brep body, BrepEdgeId selected, bool reversed, bool bothTips, double wideRate,
        double maximumRadius, double tolerance, Func<RadiusLawFrame, double, BSplineSurface?> fit,
        [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        if (!TryReadTaperFaces(body, tolerance, out var faces))
            return false;
        var edge = body.GetEdge(selected);
        var wide = (reversed ? edge.EndVertex : edge.StartVertex)!.Value;
        var tip = (reversed ? edge.StartVertex : edge.EndVertex)!.Value;
        var origin = body.GetVertex(wide).Point;
        var point = body.GetVertex(tip).Point;
        var chord = point.OffsetFrom(origin);
        var length = chord.Length;
        if (!(length > tolerance && chord.TryNormalizeDirection(out var axis)))
            return false;
        var adjacent = faces.Where(face => face.Uses.Any(use => use.Edge == selected)).ToArray();
        if (adjacent.Length != 2)
            return false;
        var (first, second) = (adjacent[0], adjacent[1]);
        if (axis.Dot(first.Inward.Cross(second.Inward)) < 0)
            (first, second) = (second, first);
        if (Math.Abs(axis.Dot(first.Inward)) * length > tolerance || Math.Abs(axis.Dot(second.Inward)) * length > tolerance ||
            !Frame3d.TryCreateFromStep(origin, axis, first.Inward, out var frame))
            return false;
        PlanarTaperCap? cap = null;
        if (!bothTips)
        {
            if (!TryReadPlanarRoundCap(body, faces, first, second, selected, wide, out cap) ||
                !(axis.Dot(cap.Face.Inward) > 1 - AngularRoundoff))
                return false;
        }

        if (!TryFitPlanarTaper(frame, first.Inward, second.Inward, point, length, bothTips, maximumRadius, wideRate, tolerance, fit,
                out var surface, out var end))
            return false;
        var range = new ParameterInterval(0, length);
        var firstRail = surface.CreateIsoCurveAtV(0).Extract(range);
        var secondRail = surface.CreateIsoCurveAtV(1).Extract(range);
        if (!ContainsRail(first, firstRail, tolerance) || !ContainsRail(second, secondRail, tolerance) ||
            cap is not null && (!IsOnSegment(firstRail.ControlPoints[0], origin, cap.FirstEnd, tolerance) ||
                !IsOnSegment(secondRail.ControlPoints[0], origin, cap.SecondEnd, tolerance) ||
                !FitsPlanarEndCut(body, cap.Face, origin, cap.FirstEnd, cap.SecondEnd, end.Edge, tolerance)))
            return false;
        foreach (var face in faces)
        {
            if (face.Id == first.Id || face.Id == second.Id || face.Id == cap?.Face.Id)
                continue;
            // A distant support may end at the tip. A support that crosses the
            // interior of the control hull needs a separate intersection trim.
            var min = origin.OffsetFrom(face.Chart.Frame.Origin).Dot(face.Inward);
            var max = min;
            foreach (var control in surface.ControlPoints)
            {
                var distance = control.OffsetFrom(face.Chart.Frame.Origin).Dot(face.Inward);
                min = Math.Min(min, distance);
                max = Math.Max(max, distance);
            }
            if (min < -tolerance && max > tolerance)
                return false;
        }

        var result = AssemblePlanarTaper(body, faces, first, second, cap, selected,
            wide, tip, reversed, surface, end, firstRail, secondRail);
        if (!result.IsManifoldSolid)
            return false;
        rounded = result;
        return true;
    }

    private static bool TryFitPlanarTaper(Frame3d frame, Vector3d inwardFirst, Vector3d inwardSecond,
        Point3d tip, double length, bool bothTips, double maximum, double wideRate, double tolerance,
        Func<RadiusLawFrame, double, BSplineSurface?> fit,
        [NotNullWhen(true)] out BSplineSurface? surface, out SplineRoundEnd end)
    {
        surface = null;
        end = default;
        var first = frame.ToLocal(inwardFirst) with { Z = 0 };
        var second = frame.ToLocal(inwardSecond) with { Z = 0 };
        if (!first.TryNormalizeDirection(out var normalA) || !second.TryNormalizeDirection(out var normalB))
            return false;
        var opening = 1 + normalA.Dot(normalB);
        if (!(opening > AngularRoundoff && opening < 2))
            return false;
        var center = normalA.Add(normalB).Divide(opening);
        var fitTolerance = BoxRoundFitTolerance(frame, new(maximum, maximum, length), wideRate != 0, tolerance);
        if (!(fitTolerance > 0))
            return false;
        var lawFrame = new RadiusLawFrame(default, new(0, 0, 1), center.Subtract(normalA), center.Subtract(normalB), opening, length);
        if (fit(lawFrame, fitTolerance) is not { } local)
            return false;
        SplineRoundEnd? cut = null;
        if (wideRate != 0 && !new BoxRoundEndFit(local, 0, fitTolerance).TryBuild(frame, out cut))
            return false;
        var points = Array.ConvertAll(local.ControlPoints.ToArray(), frame.ToWorld);
        if (bothTips)
            points.AsSpan(..local.ControlPointCountV).Fill(frame.Origin);
        points.AsSpan(^local.ControlPointCountV).Fill(tip);
        surface = new(local.DegreeU, local.DegreeV, points, local.KnotsU, local.KnotsV, local.Weights);
        if (!bothTips)
            end = cut ?? new(surface.CreateIsoCurveAtU(0), new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve());
        return true;
    }

    private static RadiusBezierSpan[] ReverseTaperLaw(ReadOnlySpan<RadiusBezierSpan> input)
    {
        var reversed = new RadiusBezierSpan[input.Length];
        for (var i = 0; i < input.Length; i++)
        {
            var span = input[^(i + 1)];
            var law = span.Law;
            var rate = span.Derivative;
            reversed[i] = new(1 - span.End, 1 - span.Start, new(law.End, law.SecondControl, law.FirstControl, law.Start),
                (-rate.End, -rate.Middle, -rate.Start));
        }
        return reversed;
    }

    private static bool IsOnSegment(Point3d foot, Point3d start, Point3d end, double tolerance)
    {
        var chord = end.OffsetFrom(start);
        if (!chord.TryNormalizeDirection(out var direction))
            return false;
        var offset = foot.OffsetFrom(start);
        var station = offset.Dot(direction);
        return station > tolerance && station < chord.Length - tolerance &&
            offset.Subtract(direction.Scale(station)).Length <= tolerance;
    }
}
