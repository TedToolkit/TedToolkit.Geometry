// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts second_order_rail_guess and rails_crossing in SolidCore's blend/fillet_geom/p2.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct RailAtCorner(Point3d Start, Vector3d Leaving, Vector3d Binormal,
        double SourceCurvature, double Offset)
    {
        public Point3d OffsetStart => Start.Along(Binormal, Offset);
    }

    private readonly record struct OsculatingRail(Vector2d Start, Vector2d Leaving, Vector2d Binormal, double Curvature);

    private static bool TryPredictMixedCornerCrossing(Brep body, BrepVertexId corner, BrepFaceId common,
        MixedEdgeSector first, double firstOffset, MixedEdgeSector second, double secondOffset, out Point3d prediction)
    {
        prediction = default;
        if (!TryReadRailAtCorner(body, corner, common, first, firstOffset, out var rail1) ||
            !TryReadRailAtCorner(body, corner, common, second, secondOffset, out var rail2))
            return false;

        var midpoint = rail1.OffsetStart.Midpoint(rail2.OffsetStart);
        if (!midpoint.IsFinite)
            return false;
        prediction = midpoint;
        var origin = rail1.Start;
        var u = rail1.Leaving;
        var v = rail1.Binormal;
        if (ToPlane(rail1) is not { } a || ToPlane(rail2) is not { } b)
            return true;

        var center = Project(midpoint.OffsetFrom(origin));
        var bestDistance = double.PositiveInfinity;
        var (firstHit, secondHit) = FindOsculatingRailCrossings(a, b);
        if (Accept(firstHit, out var firstGuess))
            prediction = firstGuess;
        if (Accept(secondHit, out var secondGuess))
            prediction = secondGuess;
        return true;

        bool Accept(Vector2d? hit, out Point3d guess)
        {
            guess = default;
            if (hit is not { } point || !((point - a.Start).Dot(a.Leaving) > 0 && (point - b.Start).Dot(b.Leaving) > 0))
                return false;
            var delta = point - center;
            var distance = double.Hypot(delta.X, delta.Y);
            if (!(distance < bestDistance))
                return false;
            guess = origin.Along(u, point.X).Along(v, point.Y);
            if (!guess.IsFinite)
                return false;
            bestDistance = distance;
            return true;
        }

        Vector2d Project(Vector3d vector) => new(vector.Dot(u), vector.Dot(v));

        OsculatingRail? ToPlane(RailAtCorner rail)
        {
            var shrink = 1 - rail.SourceCurvature * rail.Offset;
            if (shrink == 0 || !double.IsFinite(shrink))
                return null;
            return new(Project(rail.OffsetStart.OffsetFrom(origin)), Project(rail.Leaving) * Math.Sign(shrink),
                Project(rail.Binormal), rail.SourceCurvature / shrink);
        }
    }

    private static bool TryReadRailAtCorner(Brep body, BrepVertexId corner, BrepFaceId common, MixedEdgeSector sector,
        double offset, out RailAtCorner rail)
    {
        rail = default;
        var edge = body.GetEdge(sector.Edge);
        var fromStart = edge.StartVertex == corner;
        var jet = edge.Curve.EvaluateJet(fromStart ? edge.Interval.Min : edge.Interval.Max,
            fromStart ? SplineKnotSide.Right : SplineKnotSide.Left);
        if (!jet.TryGetFrenetFrame(out var frame))
            return false;

        var firstIsCommon = sector.First.Face == common;
        var commonUse = firstIsCommon ? sector.First : sector.Second;
        var commonTrim = firstIsCommon ? sector.FirstTrim : sector.SecondTrim;
        var sideUse = firstIsCommon ? sector.Second : sector.First;
        var sideTrim = firstIsCommon ? sector.SecondTrim : sector.FirstTrim;
        var fraction = fromStart ? 0d : 1d;
        if (!body.TryGetRadialFrame(commonUse, commonTrim, fraction, frame.Tangent, out var commonNormal, out _) ||
            !body.TryGetRadialFrame(sideUse, sideTrim, fraction, frame.Tangent, out var sideNormal, out var sideInward))
            return false;

        // Use the offset side selected by the signed material sector, as for a rolling-ball spine.
        var sectorSign = sideInward.Dot(commonNormal);
        if (sectorSign == 0)
            return false;
        var offsetVector = sideNormal.Scale(Math.CopySign(offset, sectorSign));
        var inFace = offsetVector.Subtract(commonNormal.Scale(offsetVector.Dot(commonNormal)));
        if (!inFace.TryNormalizeDirection(out var binormal))
            return false;

        var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
        var leaving = frame.Tangent.Dot(middle.OffsetFrom(frame.Position)) < 0 ? frame.Tangent.Scale(-1) : frame.Tangent;
        rail = new(frame.Position, leaving, binormal, frame.CurvatureVector.Dot(binormal), inFace.Length);
        return double.IsFinite(rail.Offset) && double.IsFinite(rail.SourceCurvature);
    }

    private static (Vector2d? First, Vector2d? Second) FindOsculatingRailCrossings(OsculatingRail a, OsculatingRail b)
    {
        var ka = a.Curvature;
        var kb = b.Curvature;
        if (ka == 0 && kb == 0)
        {
            var determinant = a.Binormal.Cross(b.Binormal);
            if (determinant == 0)
                return default;
            var ha = a.Start.Dot(a.Binormal);
            var hb = b.Start.Dot(b.Binormal);
            return (new((ha * b.Binormal.Y - hb * a.Binormal.Y) / determinant,
                (a.Binormal.X * hb - b.Binormal.X * ha) / determinant), null);
        }

        // Eliminate the quadratic term between k |X - q|² - 2 (X - q) · b = 0 for each rail.
        var normal = (a.Start - b.Start) * (ka * kb) + a.Binormal * kb - b.Binormal * ka;
        var height = .5 * ka * kb * (a.Start.LengthSquared - b.Start.LengthSquared) +
            kb * a.Start.Dot(a.Binormal) - ka * b.Start.Dot(b.Binormal);
        var normalSquared = normal.LengthSquared;
        if (!(normalSquared > 0 && double.IsFinite(normalSquared)))
            return default;
        var origin = normal * (height / normalSquared);
        var tangent = new Vector2d(-normal.Y, normal.X) * (1 / Math.Sqrt(normalSquared));
        var circle = Math.Abs(ka) >= Math.Abs(kb) ? a : b;
        var d = origin - circle.Start;
        var quadratic = circle.Curvature;
        var linear = 2 * (quadratic * d.Dot(tangent) - tangent.Dot(circle.Binormal));
        var constant = quadratic * d.LengthSquared - 2 * d.Dot(circle.Binormal);
        var discriminant = linear * linear - 4 * quadratic * constant;
        if (!(discriminant >= 0 && double.IsFinite(discriminant)))
            return default;
        var large = -.5 * (linear + Math.CopySign(Math.Sqrt(discriminant), linear));
        var r1 = large / quadratic;
        var r2 = large == 0 ? 0 : constant / large;
        return (origin + tangent * r1, origin + tangent * r2);
    }
}
