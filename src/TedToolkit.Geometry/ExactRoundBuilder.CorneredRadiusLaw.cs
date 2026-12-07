// Adapts the piecewise envelope assembly in SolidCore's fillet_executive/session/law_corners.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryFitCorneredRadiusLaw(Frame3d frame, Vector3d size, SplineRadiusLaw law, double tolerance,
        [NotNullWhen(true)] out RadiusRoundChain? chain)
    {
        chain = null;
        var fitTolerance = BoxRoundFitTolerance(frame, size, fitTrims: true, tolerance);
        if (!(fitTolerance > 0))
            return false;
        var clearance = Math.Min(size.X, size.Y) - tolerance;
        var length = size.Z;
        var local = new RadiusLawFrame(default, new(0, 0, 1), new(0, 1, 0), new(1, 0, 0), 1, length);
        double[] cuts = [0, .. law.CornerFractions, 1];
        var bands = new RoundBand[cuts.Length - 1];
        var zones = new RoundBand?[bands.Length - 1];
        var startRate = law.EvaluateWithDerivative(0).Derivative;
        var endRate = law.EvaluateWithDerivative(1).Derivative;
        for (var i = 0; i < bands.Length; i++)
        {
            var interval = new ParameterInterval(cuts[i] * length, cuts[i + 1] * length);
            if (!(interval.Max - interval.Min > tolerance))
                return false;
            var piece = law.ProjectiveCurve.Extract(new(cuts[i], cuts[i + 1]));
            if (i == 0 && law.Start > 0 && startRate > 0 &&
                !TryExtendRadiusLaw(piece, 0, law.Start, startRate, length, fitTolerance, out piece))
                return false;
            if (i == bands.Length - 1 && law.End > 0 && endRate < 0 &&
                !TryExtendRadiusLaw(piece, 1, law.End, endRate, length, fitTolerance, out piece))
                return false;
            if (!new RadiusLawEnvelopeFit(local, fitTolerance).TryBuild(piece, out var patch, clearance))
                return false;
            bands[i] = new(patch.Surface, null, interval);
        }
        if (law.Start > 0 && startRate != 0)
        {
            if (!new BoxRoundEndFit(bands[0].Surface, 0, fitTolerance).TryBuild(Frame3d.Identity, out var start))
                return false;
            bands[0] = bands[0] with { StartTrim = start };
        }
        if (law.End > 0 && endRate != 0)
        {
            if (!new BoxRoundEndFit(bands[^1].Surface, length, fitTolerance).TryBuild(Frame3d.Identity, out var end))
                return false;
            bands[^1] = bands[^1] with { EndTrim = end };
        }

        for (var i = 0; i < zones.Length; i++)
        {
            var fraction = cuts[i + 1];
            var (radius, beforeRate) = law.EvaluateWithDerivative(fraction, SplineKnotSide.Left);
            var afterRate = law.EvaluateWithDerivative(fraction, SplineKnotSide.Right).Derivative;
            var station = fraction * length;
            if (beforeRate < afterRate)
            {
                if (!TryCreateRadiusZone(bands[i], bands[i + 1], new(radius, radius, station), radius, fitTolerance, out var zone))
                    return false;
                zones[i] = zone;
            }
            else
            {
                if (!new RadiusPeakFit(bands[i].Surface, bands[i + 1].Surface, station, fitTolerance).TryBuild(out var before, out var after))
                    return false;
                bands[i] = bands[i] with { EndTrim = before };
                bands[i + 1] = bands[i + 1] with { StartTrim = after };
            }
        }

        var placement = Transform3d.FromFrame(frame);
        for (var i = 0; i < bands.Length; i++)
        {
            var band = bands[i];
            if (!HasOrderedTrims(band, tolerance))
                return false;
            bands[i] = band with { Surface = band.Surface.Transform(placement), StartTrim = Place(band.StartTrim), EndTrim = Place(band.EndTrim) };
        }
        for (var i = 0; i < zones.Length; i++)
        {
            if (zones[i] is { Label: BallPatchLabel ball } zone)
                zones[i] = new(zone.Surface.Transform(placement), new BallPatchLabel(frame.ToWorld(ball.Center), ball.Radius));
        }
        chain = new(bands, zones);
        return true;

        SplineRoundEnd? Place(SplineRoundEnd? trim)
        {
            if (trim is not { } value)
                return null;
            var edge = value.Edge;
            var points = edge.ControlPoints.ToArray();
            for (var i = 0; i < points.Length; i++)
                points[i] = frame.ToWorld(points[i]);
            return new(new BSplineCurve(edge.Degree, points, edge.Knots, edge.Weights), value.Trim);
        }
    }

    private static bool HasOrderedTrims(RoundBand band, double tolerance)
    {
        if (band.StartTrim is null && band.EndTrim is null)
            return band.Stations.Max - band.Stations.Min > tolerance;
        var lower = band.StartTrim?.Trim ?? ConstantStation(band.Stations.Min);
        var upper = band.EndTrim?.Trim ?? ConstantStation(band.Stations.Max);
        var pair = BSplineCurve.MakeCompatible([lower, upper], 0);
        var controls = new Point3d[pair[0].ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(pair[1].ControlPoints[i].Y - pair[0].ControlPoints[i].Y, 0, 0);
        return Certify(new BSplineCurve(pair[0].Degree, controls, pair[0].Knots), 0);

        bool Certify(BSplineCurve gap, int depth)
        {
            var points = gap.ControlPoints;
            if (points[0].X <= tolerance || points[^1].X <= tolerance)
                return false;
            var positive = true;
            foreach (var point in points)
                positive &= point.X > tolerance;
            if (positive)
                return true;
            var middle = gap.DomainStart + (gap.DomainEnd - gap.DomainStart) / 2;
            if (depth == 12 || !(gap.DomainStart < middle && middle < gap.DomainEnd))
                return false;
            var (first, last) = gap.Split(middle);
            return Certify(first, depth + 1) && Certify(last, depth + 1);
        }

        static BSplineCurve ConstantStation(double station) => new LineSegment3d(new(0, station, 0), new(1, station, 0)).ToBSplineCurve();
    }
}
