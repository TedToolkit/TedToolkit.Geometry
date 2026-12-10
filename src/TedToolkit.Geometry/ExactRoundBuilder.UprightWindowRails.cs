// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the held contact rails around the section mitres of SolidCore #23151.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record UprightWindowRoundRails(BSplineCurve2d FirstCapTrim, BSplineCurve2d FirstWallTrim,
        BSplineCurve2d SecondCapTrim, BSplineCurve2d SecondWallTrim);

    private readonly record struct WindowContactRail(BSplineCurve Curve, BSplineCurve2d Trim);

    internal static bool TryReadUprightWindowRails(Brep stock, PreparedUprightWindowRim rim, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep.WindowAssemblyRails? rails,
        [NotNullWhen(true)] out UprightWindowRoundRails? trims)
    {
        rails = null;
        trims = null;
        if (stock.GetFace(rim.Front).Plane is not { } plane ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return false;

        var firstOffset = rim.A.HeldWallPoint.OffsetFrom(stock.GetVertex(rim.A.SourceCorner).Point);
        var secondOffset = rim.B.HeldWallPoint.OffsetFrom(stock.GetVertex(rim.B.SourceCorner).Point);
        if (firstOffset.Subtract(secondOffset).Length > tolerance / 64 ||
            !ReadBand(rim.First, rim.A.Mitre.FirstTrim, rim.B.Mitre.FirstTrim, out var firstCap, out var firstWall) ||
            !ReadBand(rim.Second, rim.A.Mitre.SecondTrim, rim.B.Mitre.SecondTrim, out var secondCap, out var secondWall))
            return false;

        rails = new(firstCap.Curve, firstWall.Curve, secondCap.Curve, secondWall.Curve);
        trims = new(firstCap.Trim, firstWall.Trim, secondCap.Trim, secondWall.Trim);
        return true;

        bool ReadBand(UprightWindowBand band, BSplineCurve2d endA, BSplineCurve2d endB,
            out WindowContactRail cap, out WindowContactRail wall)
        {
            cap = wall = default;
            var capV = band.PlaneIsFirst ? 0d : 1d;
            var wallV = 1 - capV;
            var aCap = endA.Evaluate(0);
            var bCap = endB.Evaluate(0);
            var aWall = endA.Evaluate(1);
            var bWall = endB.Evaluate(1);
            var capRange = new ParameterInterval(aCap.X, bCap.X);
            var wallRange = new ParameterInterval(aWall.X, bWall.X);
            var source = stock.GetEdge(band.Guide);
            if (aCap.Y != capV || bCap.Y != capV || aWall.Y != wallV || bWall.Y != wallV ||
                !(capRange.Length > 0) || !wallRange.HasSameBounds(source.Interval) ||
                source.Curve is not BSplineCurve profile)
                return false;

            var form = band.Form.NurbsForm;
            var capIso = form.CreateIsoCurveAtV(capV, capRange);
            var wallIso = form.CreateIsoCurveAtV(wallV, wallRange);
            var capControls = capIso.ControlPoints.ToArray();
            for (var i = 0; i < capControls.Length; i++)
            {
                var point = capControls[i];
                capControls[i] = point.Along(normal, -point.GetSignedProjection(plane.Origin, normal));
            }

            // Share the two fitted mitre vertices with the cap curve. The cap curve's complete
            // displacement from the form is certified below, including both endpoint edits.
            var (start, end) = aCap.X < bCap.X ? (rim.A, rim.B) : (rim.B, rim.A);
            capControls[0] = start.Mitre.Curve.Evaluate(0);
            capControls[^1] = end.Mitre.Curve.Evaluate(0);
            var capCurve = new BSplineCurve(capIso.Degree, capControls, capIso.Knots, capIso.Weights);

            // The wall is an extrusion. Its rail retains the guide's exact profile and clock
            // translated to the depth of the held wall stations.
            var wallPoints = Array.ConvertAll(profile.ControlPoints.ToArray(), point => point.Along(firstOffset, 1));
            var wallCurve = new BSplineCurve(profile.Degree, wallPoints, profile.Knots, profile.Weights);
            if (!TryCertifyRoundIsocurve(capCurve, capIso, capRange, band.Form, tolerance, cancellationToken, out _) ||
                !TryCertifyRoundIsocurve(wallCurve, wallIso, wallRange, band.Form, tolerance, cancellationToken, out _))
                return false;

            cap = new(capCurve, IsoTrim(capRange, capV));
            wall = new(wallCurve, IsoTrim(wallRange, wallV));
            return true;
        }

        static BSplineCurve2d IsoTrim(ParameterInterval range, double v) => new(1,
            [new(range.Min, v), new(range.Max, v)], [range.Min, range.Min, range.Max, range.Max]);
    }
}
