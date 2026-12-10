// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the held-end continuation and paired round sections of SolidCore #23151.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record WindowSpine(WindowGuide Source, CircularRoundSurface3d Definition, bool PlaneIsFirst);
    private readonly record struct WindowEndSite(double U, double Neighbor, double LocalWidth, double Speed, Vector3d IntoBand,
        Point3d PlatePoint);
    private readonly record struct WindowEnd(WindowEndSite A, WindowEndSite B, bool Continue);

    private static bool TryReadWindowDefinition(Brep stock, WindowGuide guide, Vector3d inward, double radius,
        double tolerance, [NotNullWhen(true)] out WindowSpine? result)
    {
        result = null;
        if (!stock.TryTraceRollingBallSpine(guide.Id, radius, out var spine, tolerance / 16) ||
            !spine.TryCreateCircularRoundSurface(out var round) || round.RadiusLaw is not null ||
            round.Leader is not BSplineCurve { Degree: >= 3 and <= 6, ControlPoints.Length: <= 64 } ||
            round.FirstSeed is not BSplineCurve2d { Degree: 1 } || round.SecondSeed is not BSplineCurve2d { Degree: 1 } ||
            !round.Domain.U.HasSameBounds(guide.Edge.Interval))
            return false;
        var flatIsFirst = spine.FirstFace == guide.Front.Face;
        var (front, wall) = flatIsFirst ? (spine.FirstFace, spine.SecondFace) : (spine.SecondFace, spine.FirstFace);
        var flatSupport = flatIsFirst ? round.First : round.Second;
        var wallSupport = flatIsFirst ? round.Second : round.First;
        if (front != guide.Front.Face || wall != guide.Wall ||
            flatSupport.Surface is not PlanarSurface3d ||
            wallSupport.Surface is not BSplineSurface { Weights.IsEmpty: true, ControlPoints.Length: <= 128 } form ||
            (form.DegreeU, form.DegreeV) is not ((1, 3) or (3, 1)) ||
            !TryReadExtrusionRate(form.DegreeV == 1 ? form : form.SwapUV(), tolerance / 64, out var rate) ||
            !rate.TryNormalizeDirection(out var sumAxis) || sumAxis.Cross(inward).Length > 1e-10 ||
            !stock.TryReadRadialFaceSides(front, wall, out var materialFront, out var materialWall, requireMaterial: true) ||
            !spine.TryEvaluate(guide.Edge.Interval.Midpoint, out var held))
            return false;

        var u = guide.Edge.Interval.Midpoint;
        var wallUse = stock.GetRadialEdgeUses(guide.Id).ToArray().Single(use => use.Face == wall);
        if (!stock.TryGetEdgeUseFaceFrame(guide.Front, u, materialFront, out var capFrame) ||
            !stock.TryGetEdgeUseFaceFrame(wallUse, u, materialWall, out var wallFrame))
            return false;
        var planeFoot = flatIsFirst ? held.FirstContact : held.SecondContact;
        var sideFoot = flatIsFirst ? held.SecondContact : held.FirstContact;
        if (capFrame.Normal.Direction.Dot(inward) <= 0 || capFrame.Normal.Direction.Cross(inward).Length > 1e-10 ||
            Math.Abs(wallFrame.Normal.Direction.Dot(inward)) > 1e-10 ||
            held.Center.OffsetFrom(planeFoot).Subtract(capFrame.Normal.Direction.Scale(radius)).Length > tolerance / 32 ||
            held.Center.OffsetFrom(sideFoot).Subtract(wallFrame.Normal.Direction.Scale(radius)).Length > tolerance / 32)
            return false;

        result = new(guide, round, flatIsFirst);
        return true;
    }

    private static bool TryReadWindowEnd(WindowSpine a, WindowSpine b, WindowRuling ruling, Vector3d inward,
        double tolerance, out WindowEnd end)
    {
        end = default;
        if (!TryReadSite(a, ruling, tolerance, out var first) || !TryReadSite(b, ruling, tolerance, out var second))
            return false;

        // The common plate contacts define the local mitre at the plate. Opposed directions into
        // the two bands must have a nonzero, small turn. Use the tangent crossing only to choose
        // the continuation side and a finite search window; the fitted crossing is solved on the forms.
        var rank = inward.Dot(first.IntoBand.Cross(second.IntoBand));
        if (!(Math.Abs(rank) is > 1e-6 and < .02) || first.IntoBand.Dot(second.IntoBand) >= 0 ||
            Math.Abs(first.IntoBand.Dot(inward)) > 1e-8 || Math.Abs(second.IntoBand.Dot(inward)) > 1e-8)
            return false;
        var delta = second.PlatePoint.OffsetFrom(first.PlatePoint);
        var u = inward.Dot(delta.Cross(second.IntoBand)) / rank;
        var v = inward.Dot(delta.Cross(first.IntoBand)) / rank;
        // The predictor only chooses the side to continue. Its sign needs to clear the
        // coordinate roundoff amplified by the small intersection rank before the whole fit.
        var maxCoordinate = Math.Max(first.PlatePoint.MaximumMagnitude, second.PlatePoint.MaximumMagnitude);
        var predictionFloor = CertifiedGeometry.Gamma(64) * (1 + maxCoordinate) / Math.Abs(rank);
        if (!(Math.Abs(u) > predictionFloor && Math.Abs(v) > predictionFloor &&
            Math.Sign(u) == Math.Sign(v) && Math.Abs(u) < first.LocalWidth * first.Speed / 2 &&
            Math.Abs(v) < second.LocalWidth * second.Speed / 2))
            return false;
        end = new(first, second, u < 0);
        return true;

        static bool TryReadSite(WindowSpine band, WindowRuling held, double reach, out WindowEndSite site)
        {
            site = default;
            var round = band.Definition;
            var leader = (BSplineCurve)round.Leader;
            var atStart = band.Source.Start == held.Corner;
            var u = atStart ? round.Domain.U.Min : round.Domain.U.Max;
            var vs = band.PlaneIsFirst ? 0 : 1;
            var vw = 1 - vs;
            var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
            var plate = round.EvaluateWithDerivatives(u, vs, side);
            var wall = round.Evaluate(u, vw, side);
            if (wall.OffsetFrom(held.Point).Length > reach / 64 ||
                !plate.DerivativeU.TryGetLengthAndDirection(out var speed, out var across))
                return false;
            var selected = atStart ? leader.Knots.ToArray().First(knot => knot > u) : leader.Knots.ToArray().Last(knot => knot < u);
            var width = Math.Abs(selected - u) / 4096;
            if (!(width > 0 && double.IsFinite(speed)))
                return false;
            site = new(u, selected, width, speed, atStart ? across : across.Scale(-1), plate.Point);
            return true;
        }
    }

    private static bool TryContinueWindowBand(WindowSpine band, WindowEndSite site, double tolerance,
        [NotNullWhen(true)] out CircularRoundSurface3d? extended)
    {
        extended = null;
        var round = band.Definition;
        var leader = (BSplineCurve)round.Leader;
        var a = (BSplineCurve2d)round.FirstSeed;
        var b = (BSplineCurve2d)round.SecondSeed;
        var wall = band.PlaneIsFirst ? round.Second : round.First;
        var seed = band.PlaneIsFirst ? b : a;
        var wallForm = (BSplineSurface)wall.Surface;
        var profileIsU = wallForm.DegreeU == 3;
        var profile = profileIsU ? wallForm.ActiveSurfaceBounds.U : wallForm.ActiveSurfaceBounds.V;
        var atStart = site.U < site.Neighbor;
        var debit = atStart ? -site.LocalWidth : site.LocalWidth;
        var limit = site.U + debit;
        var (end, rate) = seed.EvaluateWithDerivative(site.U, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
        var held = profileIsU ? end.X : end.Y;
        var displacement = debit * (profileIsU ? rate.X : rate.Y);
        var boundary = displacement < 0 ? profile.Min : profile.Max;
        if (!(Math.Abs(displacement) > 0 && Math.Abs(displacement) < profile.Length / 128 &&
            Math.Abs(held - boundary) <= Math.Abs(displacement)))
            return false;

        var continued = leader.ExtendToParameter(limit);
        var terminal = new ParameterInterval(Math.Min(site.U, site.Neighbor), Math.Max(site.U, site.Neighbor));
        if (continued.Degree != leader.Degree || continued.Weights.Length != leader.Weights.Length ||
            !ValidWindowWeights(continued) ||
            !leader.TryBoundCorrespondenceGap(terminal, continued, terminal, out var heldGap) ||
            heldGap > tolerance / 32)
            return false;

        var form = wallForm.ContinueEndpointSpanTo(boundary + 4 * displacement,
            profileIsU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V);
        var continuedWall = wall with { Surface = form };
        var first = band.PlaneIsFirst ? round.First : continuedWall;
        var second = band.PlaneIsFirst ? continuedWall : round.Second;
        var candidate = CreateCircularRoundSurface(first, second, continued, ContinueSeed(a, limit), ContinueSeed(b, limit),
            tolerance: round.Tolerance);
        if (candidate.Domain.U.HasSameBounds(round.Domain.U) || !candidate.Domain.U.Contains(limit))
            return false;
        for (var across = 0; across <= 1; across++)
            if (candidate.Evaluate(site.U, across).OffsetFrom(round.Evaluate(site.U, across)).Length > tolerance / 32)
                return false;

        extended = candidate;
        return true;

        static BSplineCurve2d ContinueSeed(BSplineCurve2d curve, double end)
        {
            var controls = Array.ConvertAll(curve.ControlPoints.ToArray(), p => new Point3d(p.X, p.Y, 0));
            var spline = new BSplineCurve(curve.Degree, controls, curve.Knots).ExtendToParameter(end);
            return new(spline.Degree, Array.ConvertAll(spline.ControlPoints.ToArray(), p => new Point2d(p.X, p.Y)), spline.Knots);
        }
    }

    private static bool TryFitWindowJoin(UprightWindowBand a, UprightWindowBand b, WindowEnd end, WindowRuling ruling,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out UprightWindowJoin? join)
    {
        join = null;
        if (!TryFitUprightSectionMitre(ReadSide(a, end.A), ReadSide(b, end.B), ruling.Point, tolerance, out var fit,
                cancellationToken) ||
            a.OriginalU.Contains(fit.FirstTrim.Evaluate(0).X) == end.Continue ||
            b.OriginalU.Contains(fit.SecondTrim.Evaluate(0).X) == end.Continue)
            return false;
        join = new(ruling.Corner, ruling.Edge, ruling.Parameter, ruling.Point, fit);
        return true;

        static UprightSectionMitreSide ReadSide(UprightWindowBand band, WindowEndSite site)
        {
            var domain = band.Form.Domain.U;
            var box = new ParameterInterval(Math.Max(domain.Min, site.U - 2 * site.LocalWidth),
                Math.Min(domain.Max, site.U + 2 * site.LocalWidth));
            return new(band.Form, box, site.U, band.PlaneIsFirst);
        }
    }
}
