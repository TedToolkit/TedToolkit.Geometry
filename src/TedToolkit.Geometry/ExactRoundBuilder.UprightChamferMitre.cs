// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.Diagnostics.CodeAnalysis;
using Box3 = TedToolkit.Geometry.RoundedVector3d;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record UprightChamferMitres(UprightChamferMitre First, UprightChamferMitre Last);

    internal sealed record UprightChamferMitre(BSplineCurve Curve, BSplineCurve2d ExteriorTrim, BSplineCurve2d NotchTrim,
        ParameterInterval ExteriorCapRoot, ParameterInterval NotchCapRoot, double ReferenceDebit, double WallPinDebit,
        double ExteriorStoredLift, double NotchStoredLift, double ExteriorLift, double NotchLift);

    // Both traces use [0,1] from the cap ends to the retained wall vertices. The stored-form
    // lift bounds and the complete bounds to the procedural supports are reported separately.
    internal static bool TryPrepareUprightChamferMitres(Brep.ChamferRetainedWalls walls,
        ProceduralBlendSurface3d exteriorForm, ProceduralBlendSurface3d notchForm, double topSetback, double wallSetback,
        double tolerance, [NotNullWhen(true)] out UprightChamferMitres? mitres, CancellationToken token = default)
    {
        mitres = null;
        token.ThrowIfCancellationRequested();
        if (!double.IsFinite(topSetback) || !double.IsFinite(wallSetback) || !double.IsFinite(tolerance) ||
            !(tolerance > 0 && topSetback > 32 * tolerance && wallSetback > 32 * tolerance) ||
            !ReferenceEquals(walls.Stock, walls.Guide.Body))
            return false;
        try
        {
            return ReadUprightChamferMitres(walls, exteriorForm, notchForm, topSetback, wallSetback, tolerance,
                out mitres, token);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private readonly record struct ChamferMitreRootCell(double From, double To, Interval Exterior, Interval Notch);

    private readonly record struct ChamferMitreFitStation(Point3d Position, Vector3d Rate, Point2d Exterior, Vector2d ExteriorRate,
        Point2d Notch, Vector2d NotchRate);

    private static bool ReadUprightChamferMitres(Brep.ChamferRetainedWalls walls, ProceduralBlendSurface3d exteriorForm,
        ProceduralBlendSurface3d notchForm, double setback, double depth, double tolerance,
        [NotNullWhen(true)] out UprightChamferMitres? mitres, CancellationToken token)
    {
        mitres = null;
        var guide = walls.Guide;
        var body = guide.Body;
        var outside = body.GetEdge(guide.Exterior);
        var rim = body.GetEdge(guide.Notch);
        var size = ChamferSize.FromSetbacks(setback, depth);
        if (outside.Curve is not BSplineCurve { Weights.IsEmpty: true, Degree: 3 } actual ||
            rim.Curve is not BSplineCurve notch || rim.CurveLabel is not Circle3d circle || !(circle.Radius > 0) ||
            outside.StartVertex != guide.FirstMouth || rim.StartVertex != guide.FirstMouth ||
            outside.EndVertex != guide.LastMouth || rim.EndVertex != guide.LastMouth ||
            walls.First.Mouth != guide.FirstMouth || walls.Last.Mouth != guide.LastMouth || walls.First.Ruling == walls.Last.Ruling ||
            body.GetFace(guide.Cap).Plane is not { } cap ||
            !ValidateForm(exteriorForm, guide.Exterior, walls.Exterior, outside, cap) ||
            !ValidateForm(notchForm, guide.Notch, guide.Wall, rim, cap) ||
            body.GetOutwardSeamFaceUses(guide.Exterior) is not { } sides)
            return false;
        var capSide = sides.First.Face == guide.Cap ? sides.First : sides.Second;
        var wallSide = sides.First.Face == guide.Cap ? sides.Second : sides.First;
        if (capSide.Face != guide.Cap || wallSide.Face != walls.Exterior ||
            body.GetRadialEdgeUses(guide.Exterior).ToArray().Where(use => use.Face == guide.Cap).ToArray() is not [var capUse])
            return false;
        var trim = body.GetLoop(body.GetFace(guide.Cap).Loops[capUse.LoopIndex]).GetTrim(capUse.TrimIndex);
        var tangent = actual.EvaluateJet(outside.Interval.Midpoint).FirstDerivative;
        if (!body.TryGetRadialFrame(capSide, new(guide.Exterior, trim.IsReversed, trim.ParameterCurve), .5,
                tangent, out var outward, out var into) ||
            !tangent.Cross(into).TryNormalizeDirection(out var travelAxis) || !outward.TryNormalizeDirection(out var capNormal))
            return false;
        var side = Math.Sign(travelAxis.Dot(outward));
        var normal = new Box3(cap.AxisU).Cross(new Box3(cap.AxisV));
        var normalLength = normal.ScaledLength();
        if (side == 0 || !(normalLength.Low > 0))
            return false;
        normal /= normalLength;
        if (normal.Dot(new(outward)).High < 0)
            normal *= -1;
        if (normal.Dot(new(outward)).Low <= 0)
            return false;
        var center = new Box3(circle.Center);
        var origin = new Box3(cap.Origin);
        var centerHeight = normal.Dot(center - origin);
        var capCenter = center - normal * centerHeight;
        var circleTilt = normal.Cross(new(circle.Frame.ZAxis)).ScaledLength().High;

        if (!TryFitMouth(walls.First, increasingExterior: true, out var first) ||
            !TryFitMouth(walls.Last, increasingExterior: false, out var last))
            return false;
        mitres = new(first, last);
        return true;

        bool TryFitMouth(Brep.ChamferRetainedMouth mouth, bool increasingExterior,
            [NotNullWhen(true)] out UprightChamferMitre? mitre)
        {
            mitre = null;
            const int maximumDepth = 13;
            var wallU = increasingExterior ? outside.Interval.Min : outside.Interval.Max;
            var wallW = increasingExterior ? rim.Interval.Min : rim.Interval.Max;
            if (!FindCapWindows(wallU, wallW, increasingExterior, out var capU, out var capW))
                return false;
            var minU = Math.Min(wallU, capU.Min);
            var maxU = Math.Max(wallU, capU.Max);
            var minW = Math.Min(wallW, capW.Min);
            var maxW = Math.Max(wallW, capW.Max);
            var extRange = new Interval(minU, maxU);
            var notchRange = new Interval(minW, maxW);
            if (!ReadChamferMitreSmoothReference(actual, new(minU, maxU), wallU, out var smooth, out var positionDebit, out var derivativeDebit))
                return false;
            ChamferMitreCubic? bank = null;
            if (!ReferenceEquals(smooth, actual))
            {
                if (!TryReadChamferMitreCubic(smooth, new(minU, maxU), out var continued))
                    return false;
                bank = continued;
            }
            if (!ReadExteriorJet(wallU, 2, out var wallProfile))
                return false;
            if (!ReadNotch(wallW, out var anchor, out _) ||
                !ReadWallBinding(mouth, out var held, out var pinnedWall, out var wallTilt, out var pinDebit))
                return false;

            var sharp = PlaneVector(wallProfile.Position - capCenter);
            var shift = anchor - sharp;
            var anchorRadius = anchor.ScaledLength();
            var radiusShift = (Interval)circle.Radius - anchorRadius;
            var expansion = setback + radiusShift;
            var wallPosition = capCenter + anchor - normal * depth;
            var anchorDebit = shift.ScaledLength() + (Interval)radiusShift.Magnitude + (wallPosition - held).ScaledLength();
            var probeAxis = PlaneVector(wallProfile.First);
            var direction = new Box3(new Vector3d(ChamferMitreMid(probeAxis.X), ChamferMitreMid(probeAxis.Y), ChamferMitreMid(probeAxis.Z)));
            var directionLength = direction.ScaledLength().High;
            if (!(directionLength > 0 && double.IsFinite(directionLength)) || !ReadExteriorJet(extRange, 1, out var all))
                return false;
            var velocityHull = PlaneVector(all.First);
            var minimumSpeed = ReadSpeed(velocityHull).Low;
            if (!(minimumSpeed > 0))
                return false;
            var tiltDebit = (Interval)centerHeight.Magnitude + ((Interval)circle.Radius + setback) * (4 * (Interval)circleTilt) +
                normal.Dot(all.Position - origin).Magnitude + (Interval)depth * (2 * (Interval)wallTilt) +
                2 * (Interval)setback * normal.Dot(all.First).Magnitude / minimumSpeed;
            // Compare the source tangent first to the continued tangent, then to its planar projection.
            var referenceDebit = anchorDebit + tiltDebit + positionDebit + 2 * (Interval)setback * derivativeDebit / minimumSpeed;
            if (!(referenceDebit.High <= tolerance / 64) || !ReadProfile(wallU, out _, out _, out var wallNormal, out _))
                return false;

            var wallStep = wallNormal * setback - shift;
            var certified = new List<ChamferMitreRootCell>();
            Interval? previousU = null, previousW = null;
            Interval capRoot = default, capClock = default;
            if (!Append(0, 1, 0))
                return false;
            return capU.Contains(capRoot.Low) && capU.Contains(capRoot.High) && capW.Contains(capClock.Low) && capW.Contains(capClock.High) &&
                FitBothTrims(out mitre);

            bool Append(double from, double to, int level)
            {
                token.ThrowIfCancellationRequested();
                var fraction = new Interval(from, to);
                if (Tube(fraction, out var u, out var w) &&
                    (!previousU.HasValue || SharesEndpoint(from, previousU.Value.Hull(u), previousW!.Value.Hull(w))))
                {
                    if (to == 1 && (!ReadPointRoot(1, out capRoot, out capClock) ||
                            !ContainsChamferMitreRoot(u, capRoot) || !ContainsChamferMitreRoot(w, capClock)))
                        return false;
                    certified.Add(new(from, to, u, w));
                    previousU = u;
                    previousW = w;
                    return true;
                }
                if (level == maximumDepth)
                {
                    return false;
                }
                var middle = double.Lerp(from, to, .5);
                return Append(from, middle, level + 1) && Append(middle, to, level + 1);
            }

            bool Tube(Interval s, out Interval u, out Interval w)
            {
                u = w = default;
                var mid = ChamferMitreMid(s);
                if (!ReadPointRoot(s.Low, out var a, out var aw) || !ReadPointRoot(s.High, out var b, out var bw) ||
                    !ReadPointRoot(mid, out var m, out var mw))
                    return false;
                u = PadChamferMitreRoot(a.Hull(m).Hull(b), extRange);
                w = PadChamferMitreRoot(aw.Hull(mw).Hull(bw), notchRange);
                if (!ReadRadial(u, s, out var radial, out var du, out var ds, out _, out var fu, out var fs) ||
                    !ChamferMitreSign(fu, increasingExterior) || !ExteriorEnd(u.Low, s, positive: !increasingExterior) ||
                    !ExteriorEnd(u.High, s, positive: increasingExterior) ||
                    !ReadNotch(w, out var notchRay, out var notchRate) || radial.Dot(notchRay).Low <= 0 ||
                    normal.Dot(radial.Cross(notchRate)).Low <= 0 ||
                    !ReadRadial(m, mid, out var midRay, out _, out _, out _, out _, out _))
                    return false;

                // Differentiate the azimuth along the proved radial root branch, preserving the actual notch clock.
                var rate = ds - du * (fs / fu);
                return NotchEnd(w.Low, false) && NotchEnd(w.High, true);

                bool NotchEnd(double knot, bool positive)
                {
                    if (!ReadNotch(knot, out var ray, out _))
                        return false;
                    var derivative = normal.Dot(rate.Cross(ray));
                    if (s.Low == 0 && knot == wallW)
                        return ChamferMitreSign(derivative, positive);
                    return ChamferMitreSign(normal.Dot(midRay.Cross(ray)) + derivative * (s - mid), positive);
                }
            }

            bool ExteriorEnd(double u, Interval s, bool positive)
            {
                if (s.Low == 0 && u == wallU)
                {
                    // F(uWall,s) is identically zero at s=0. Prove the sign of F/s without division by s.
                    var factor = 2 * anchor.Dot(wallStep) - 2 * anchorRadius * expansion + s *
                        (wallStep.LengthSquared() - expansion.Square());
                    return ChamferMitreSign(factor, positive);
                }
                var middle = ChamferMitreMid(s);
                return ReadRadial(u, middle, out _, out _, out _, out var value, out _, out _) &&
                    ReadRadial(u, s, out _, out _, out _, out _, out _, out var slope) &&
                    ChamferMitreSign(value + slope * (s - middle), positive);
            }

            bool SharesEndpoint(double s, Interval u, Interval w) =>
                ReadRadial(u, s, out var p, out _, out _, out _, out var fu, out _) && ChamferMitreSign(fu, increasingExterior) &&
                ReadNotch(w, out var q, out var qw) && p.Dot(q).Low > 0 && normal.Dot(p.Cross(qw)).Low > 0;

            bool ReadPointRoot(double s, out Interval u, out Interval w)
            {
                u = wallU;
                w = wallW;
                if (s == 0)
                    return true;
                if (!TryIsolateChamferMitreRoot(extRange, increasingExterior, ExteriorValue, out u) ||
                    !ReadRadial(u, s, out var ray, out _, out _, out _, out _, out _))
                    return false;
                return TryIsolateChamferMitreRoot(notchRange, true, NotchValue, out w);

                Interval ExteriorValue(double t) => ReadRadial(t, s, out _, out _, out _, out var value, out _, out _)
                    ? value : Interval.Whole;
                Interval NotchValue(double t) => ReadNotch(t, out var p, out _) ? normal.Dot(ray.Cross(p)) : Interval.Whole;
            }

            bool ReadRadial(Interval u, Interval s, out Box3 point, out Box3 along, out Box3 across,
                out Interval value, out Interval fu, out Interval fs)
            {
                point = along = across = default;
                value = fu = fs = default;
                if (!ReadProfile(u, out var position, out var velocity, out var inward, out var inwardRate))
                    return false;
                across = inward * setback - shift;
                var d = PlaneVector(position - wallProfile.Position) + across * s;
                point = anchor + d;
                along = velocity + inwardRate * (s * setback);
                var expansionAt = expansion * s;
                var radius = anchorRadius + expansionAt;
                value = anchor.Dot(d) * 2 + d.LengthSquared() - expansionAt * (2 * anchorRadius + expansionAt);
                fu = point.Dot(along) * 2;
                fs = (point.Dot(across) - radius * expansion) * 2;
                return value.IsFinite && fu.IsFinite && fs.IsFinite;
            }

            bool ReadProfile(Interval u, out Box3 position, out Box3 velocity, out Box3 inward, out Box3 inwardRate)
            {
                position = velocity = inward = inwardRate = default;
                if (!ReadExteriorJet(u, 2, out var jet))
                    return false;
                position = jet.Position;
                velocity = PlaneVector(jet.First);
                var acceleration = PlaneVector(jet.Second);
                var speed = ReadSpeed(velocity);
                if (!(speed.Low > 0))
                    return false;
                inward = normal.Cross(velocity) * side / speed;
                inwardRate = normal.Cross(acceleration) * side / speed - inward * (velocity.Dot(acceleration) / speed.Square());
                return inward.IsFinite && inwardRate.IsFinite;
            }

            bool ReadExteriorJet(Interval u, int order, out SurfaceCertification.GapCurveJet jet) => bank is { } cubic
                ? cubic.TryRead(u, out jet)
                : SurfaceCertification.TryReadGapCurveJetAcrossSpans(smooth, u, order, out jet);

            Interval ReadSpeed(Box3 velocity)
            {
                var speed = velocity.ScaledLength();
                return bank.HasValue ? new(Math.Max(speed.Low, (velocity.Dot(direction) / directionLength).Low), speed.High) : speed;
            }

            bool FitBothTrims([NotNullWhen(true)] out UprightChamferMitre? fitted)
            {
                fitted = null;
                var sharedDebit = referenceDebit.TightAdd(pinDebit).High;
                var exteriorRoom = Room(exteriorForm);
                var notchRoom = Room(notchForm);
                if (!(exteriorRoom > 0 && notchRoom > 0) || !ReadFitStation(1, out var capEnd) || !ReadFitStation(0, out var wallEnd))
                    return false;

                var points = new List<Point3d> { capEnd.Position };
                var exteriorUv = new List<Point2d> { capEnd.Exterior };
                var notchUv = new List<Point2d> { capEnd.Notch };
                var breaks = new List<double> { 0 };
                var worstExterior = 0d;
                var worstNotch = 0d;
                var stationCache = new Dictionary<double, ChamferMitreFitStation> { [1] = capEnd, [0] = wallEnd };
                for (var i = certified.Count - 1; i >= 0; --i)
                {
                    var cell = certified[i];
                    if (!At(cell.To, out var first) || !At(cell.From, out var last) || !Fit(cell, cell.To, cell.From, first, last, 0))
                        return false;
                }

                var knots = SurfaceIntersections.ClampedKnots(breaks, 3);
                var curve = new BSplineCurve(3, points.ToArray(), knots);
                var onExterior = new BSplineCurve2d(3, exteriorUv.ToArray(), knots);
                var onNotch = new BSplineCurve2d(3, notchUv.ToArray(), knots);
                if (curve.Evaluate(0) != capEnd.Position || curve.Evaluate(1) != pinnedWall ||
                    onExterior.Evaluate(0) != capEnd.Exterior || onNotch.Evaluate(0) != capEnd.Notch ||
                    onExterior.Evaluate(1) != new Point2d(wallU, 1) || onNotch.Evaluate(1) != new Point2d(wallW, 1))
                    return false;
                fitted = new(curve, onExterior, onNotch, new(capRoot.Low, capRoot.High), new(capClock.Low, capClock.High),
                    referenceDebit.High, pinDebit, worstExterior, worstNotch,
                    Total(worstExterior, exteriorForm), Total(worstNotch, notchForm));
                return true;

                double Room(ProceduralBlendSurface3d form) => ((Interval)tolerance).TightSubtract(form.FormDeviationBound).TightSubtract(sharedDebit).Low;
                double Total(double lift, ProceduralBlendSurface3d form) => ((Interval)lift).TightAdd(form.FormDeviationBound).TightAdd(sharedDebit).High;

                bool At(double s, out ChamferMitreFitStation station)
                {
                    if (stationCache.TryGetValue(s, out station))
                        return true;
                    if (!ReadFitStation(s, out station))
                        return false;
                    stationCache.Add(s, station);
                    return true;
                }

                bool Fit(ChamferMitreRootCell cell, double startS, double endS, ChamferMitreFitStation first, ChamferMitreFitStation last, int subdivision)
                {
                    token.ThrowIfCancellationRequested();
                    var from = 1 - startS;
                    var to = 1 - endS;
                    var third = (to - from) / 3;
                    var interval = new ParameterInterval(from, to);
                    Point3d[] xyz = [first.Position, first.Position.Along(first.Rate, third), last.Position.Along(last.Rate, -third), last.Position];
                    var aUv = ReadTrim(first.Exterior, first.ExteriorRate, last.Exterior, last.ExteriorRate, third);
                    var bUv = ReadTrim(first.Notch, first.NotchRate, last.Notch, last.NotchRate, third);
                    double[] patchKnots = [from, from, from, from, to, to, to, to];
                    if (KeepsBranch(aUv, cell.Exterior, exteriorForm) && KeepsBranch(bUv, cell.Notch, notchForm) &&
                        Enumerable.Range(1, xyz.Length - 1).All(i => normal.Dot(new Box3(xyz[i]) - new Box3(xyz[i - 1])).High < 0))
                    {
                        var edge = new BSplineCurve(3, xyz, patchKnots);
                        var a = new BSplineCurve2d(3, aUv, patchKnots);
                        var b = new BSplineCurve2d(3, bUv, patchKnots);
                        if (CurveGapQueries.TryBoundLiftGapInDomain(edge, a, exteriorForm.NurbsForm, exteriorForm.Domain, interval,
                                exteriorRoom, token, out var aGap, usePolynomialPieces: true) && Total(aGap, exteriorForm) <= tolerance &&
                            CurveGapQueries.TryBoundLiftGapInDomain(edge, b, notchForm.NurbsForm, notchForm.Domain, interval,
                                notchRoom, token, out var bGap, usePolynomialPieces: true) && Total(bGap, notchForm) <= tolerance)
                        {
                            points.AddRange(xyz.AsSpan(1));
                            exteriorUv.AddRange(aUv.AsSpan(1));
                            notchUv.AddRange(bUv.AsSpan(1));
                            breaks.Add(to);
                            worstExterior = Math.Max(worstExterior, aGap);
                            worstNotch = Math.Max(worstNotch, bGap);
                            return true;
                        }
                    }

                    if (subdivision == 7)
                    {
                        return false;
                    }
                    var middle = double.Lerp(endS, startS, .5);
                    return At(middle, out var joint) && Fit(cell, startS, middle, first, joint, subdivision + 1) &&
                        Fit(cell, middle, endS, joint, last, subdivision + 1);
                }

                bool ReadFitStation(double s, out ChamferMitreFitStation station)
                {
                    station = default;
                    if (!ReadPointRoot(s, out var u, out var w) || !ReadRadial(u, s, out var ray, out var du, out var ds, out _, out var fu, out var fs) ||
                        !ChamferMitreSign(fu, increasingExterior) || !ReadNotch(w, out var rimRay, out var rimDerivative))
                        return false;
                    var uRate = -1 * (fs / fu);
                    var rayRate = ds + du * uRate;
                    var gw = normal.Dot(ray.Cross(rimDerivative));
                    if (!(gw.Low > 0))
                        return false;
                    var wRate = -1 * (normal.Dot(rayRate.Cross(rimRay)) / gw);
                    var space = capCenter + ray - normal * ((1 - (Interval)s) * depth);
                    var reference = s == 0 ? pinnedWall : new Point3d(ChamferMitreMid(space.X), ChamferMitreMid(space.Y), ChamferMitreMid(space.Z));
                    var rate = rayRate + normal * depth;
                    if (!ReadUv(exteriorForm, s, ChamferMitreMid(u), ChamferMitreMid(uRate), capNormal, out var a, out var aRate) ||
                        !ReadUv(notchForm, s, ChamferMitreMid(w), ChamferMitreMid(wRate), capNormal, out var b, out var bRate))
                        return false;
                    station = new(reference, new(-ChamferMitreMid(rate.X), -ChamferMitreMid(rate.Y), -ChamferMitreMid(rate.Z)), a, aRate, b, bRate);
                    return station.Position.IsFinite && station.Rate.IsFinite;
                }
            }

            bool ReadUv(ProceduralBlendSurface3d form, double s, double u, double uRate, Vector3d capNormal,
                out Point2d uv, out Vector2d uvRate)
            {
                uv = default;
                uvRate = default;
                if (!form.Domain.U.Contains(u))
                    return false;
                var surface = form.NurbsForm;
                var rule = surface.CreateIsoCurveAtU(u);
                if (rule.Degree != 1 || rule.ControlPoints is not [var first, var second] || !rule.IsClamped ||
                    !new ParameterInterval(0, 1).HasSameBounds(rule.DomainStart, rule.DomainEnd))
                    return false;
                var h0 = first.GetSignedProjection(cap.Origin, capNormal);
                var h1 = second.GetSignedProjection(cap.Origin, capNormal);
                var head = h0 - h1;
                var heightRoom = form.FormDeviationBound + tolerance / 64;
                if (!(head > 0) || Math.Abs(h0) > heightRoom || Math.Abs(h1 + depth) > heightRoom)
                    return false;
                var distance = -(1 - s) * depth;
                var fraction = (h0 - distance) / head;
                var w0 = rule.Weights.IsEmpty ? 1 : rule.Weights[0];
                var w1 = rule.Weights.IsEmpty ? 1 : rule.Weights[1];
                if (!(w0 > 0 && w1 > 0))
                    return false;
                // Invert the actual rational ruling's physical height. The wall and cap themselves own their exact V boundaries.
                var v = s == 0 ? 1 : s == 1 ? 0 : fraction * w0 / ((1 - fraction) * w1 + fraction * w0);
                if (!form.Domain.V.Contains(v))
                    return false;
                var (_, along, across) = surface.EvaluateWithDerivatives(u, v);
                var hv = across.Dot(capNormal);
                if (!(hv < 0))
                    return false;
                var vRate = (depth - along.Dot(capNormal) * uRate) / hv;
                if (!(double.IsFinite(uRate) && double.IsFinite(vRate)))
                    return false;
                uv = new(u, v);
                uvRate = new(-uRate, -vRate);
                return true;
            }

            static bool KeepsBranch(Point2d[] controls, Interval tube, ProceduralBlendSurface3d form)
            {
                for (var i = 0; i < controls.Length; ++i)
                {
                    var uv = controls[i];
                    if (!form.Domain.Contains(uv) || uv.X < tube.Low || uv.X > tube.High || i > 0 && !(uv.Y > controls[i - 1].Y))
                        return false;
                }
                return true;
            }

            static Point2d[] ReadTrim(Point2d a, Vector2d da, Point2d b, Vector2d db, double h) =>
                [a, new(Math.FusedMultiplyAdd(h, da.X, a.X), Math.FusedMultiplyAdd(h, da.Y, a.Y)),
                    new(Math.FusedMultiplyAdd(-h, db.X, b.X), Math.FusedMultiplyAdd(-h, db.Y, b.Y)), b];

        }

        bool ReadWallBinding(Brep.ChamferRetainedMouth mouth, out Box3 point, out Point3d pinnedWall, out double tilt, out double pinDebit)
        {
            point = default;
            pinnedWall = default;
            tilt = pinDebit = 0;
            var edge = body.GetEdge(mouth.Ruling);
            if (edge.Curve is not BSplineCurve curve || !ReferenceEquals(curve, mouth.Edge.Curve) ||
                mouth.Exterior.Source.Face != wallSide.Face || mouth.Notch.Source.Face != guide.Wall ||
                mouth.Ruling == guide.Exterior || mouth.Ruling == guide.Notch)
                return false;
            var range = new Interval(edge.Interval.Min, edge.Interval.Max);
            if (!(range.Low < range.High) || !CertifiedCurveSegments.TryRead(curve, edge.Interval, false, 0, out var nets) ||
                nets.Count != 1 || nets[0].Length < 2 || nets[0].Any(control => !(control.Weight.Low > 0)))
                return false;

            var increasing = edge.EndVertex == mouth.Mouth;
            if (increasing ? edge.StartVertex != mouth.Remote : edge.StartVertex != mouth.Mouth || edge.EndVertex != mouth.Remote)
                return false;
            if (mouth.Edge.Interval != new ParameterInterval(increasing ? edge.Interval.Min : edge.Interval.Max, mouth.Parameter))
                return false;
            var polygon = nets[0];
            var previous = polygon[0].Project();
            for (var i = 1; i < polygon.Length; ++i)
            {
                token.ThrowIfCancellationRequested();
                var next = polygon[i].Project();
                var leg = next - previous;
                var advance = normal.Dot(leg) * (increasing ? 1 : -1);
                if (!(advance.Low > 0))
                    return false;
                tilt = Math.Max(tilt, (PlaneVector(leg).ScaledLength() / advance).High);
                previous = next;
            }

            // With positive weights the derivative is a positive combination of directed control differences:
            // each pair i>j is weighted by (i-j) w_i w_j B_i B_j / (t(1-t) W²). The whole curve keeps the
            // projected height sign and the cone bound just proved for adjacent legs. This keeps the raw clock.
            if (!double.IsFinite(tilt) || !TryIsolateChamferMitreRoot(range, increasing, Height, out var clock) ||
                !(range.Low < clock.Low && clock.High < range.High && clock.Low <= mouth.Parameter && mouth.Parameter <= clock.High) ||
                !CertifiedCurveSegments.TryRead(curve, new(clock.Low, clock.High), false, 0, out var rootNets) ||
                rootNets.Count != 1 || rootNets[0].Any(control => !(control.Weight.Low > 0)))
                return false;

            point = rootNets[0][0].Project();
            foreach (var control in rootNets[0].AsSpan(1))
            {
                var p = control.Project();
                point = new(point.X.Hull(p.X), point.Y.Hull(p.Y), point.Z.Hull(p.Z));
            }
            var level = normal.Dot(point - origin) + depth;
            pinnedWall = mouth.Vertex.Point;
            pinDebit = (point - new Box3(pinnedWall)).ScaledLength().High;
            return point.IsFinite && pinnedWall.IsFinite && level.Low <= 0 && level.High >= 0 && pinDebit <= tolerance / 64;

            Interval Height(double t)
            {
                token.ThrowIfCancellationRequested();
                var knotSide = t == range.High ? SplineKnotSide.Left : SplineKnotSide.Right;
                return CertifiedCurveSegments.TryGetPoint(curve, t, knotSide, out var p)
                    ? normal.Dot(p - origin) + depth : Interval.Whole;
            }
        }

        bool ValidateForm(ProceduralBlendSurface3d form, BrepEdgeId edge, BrepFaceId wall, BrepEdge held, PlanarSurface3d ownedCap)
        {
            token.ThrowIfCancellationRequested();
            if (!form.HasVerifiedSplineForm || !(0 <= form.FormDeviationBound && form.FormDeviationBound < tolerance) ||
                form.Definition is not ChamferSurface3d definition || !ReferenceEquals(definition.Leader, held.Curve) ||
                !ReferenceEquals(definition.First.Surface, ownedCap) || form.ParameterMap != ProceduralBlendParameterMap.Identity ||
                form.HasSectionContinuation || form.Domain.U != held.Interval || form.Domain.V != new ParameterInterval(0, 1) ||
                form.NurbsForm.DegreeV != 1 || !(definition.Tolerance > 0 && definition.Tolerance <= tolerance))
                return false;
            var radial = body.GetRadialEdgeUses(edge);
            if (wall == guide.Cap || radial.Length != 2 ||
                !(radial[0].Face == guide.Cap && radial[1].Face == wall || radial[0].Face == wall && radial[1].Face == guide.Cap))
                return false;

            // Replay only detached support preparation from the authored radial pair. Its chart can
            // be the owner's analytically continued or rescaled chart with a signed natural normal.
            // Compare the complete immutable charts and seed clocks without refitting either surface.
            var replayed = body.TryCreateChamferSurface(edge, guide.Cap, size, out var canonical, definition.Tolerance);
            token.ThrowIfCancellationRequested();
            return replayed && canonical is not null && MatchesUprightChamferDefinition(definition, canonical);
        }

        // These local searches propose the cap windows. The connected outward interval root tubes
        // below prove both original clock roots, their branch direction and all intermediate sections.
        bool FindCapWindows(double wallU, double wallW, bool increasing, out ParameterInterval capU, out ParameterInterval capW)
        {
            capU = capW = default;
            if (!ReadCapRay(wallU, out _, out var exteriorSpeed) || !ReadNotch(wallW, out _, out var notchRate) ||
                !FindWindow(outside.Interval, wallU, increasing, setback / exteriorSpeed, RadiusResidual, true, out var uRoot) ||
                !ReadCapRay(ChamferMitreMid(uRoot), out var capRay, out _) ||
                !FindWindow(rim.Interval, wallW, increasing, setback / notchRate.ScaledLength().Low, AzimuthResidual, increasing, out var wRoot))
                return false;
            capU = CapWindow(uRoot, wallU, outside.Interval, 256);
            capW = CapWindow(wRoot, wallW, rim.Interval, 96);
            return capU.Length > 0 && capW.Length > 0 && !capU.Contains(wallU) && !capW.Contains(wallW);

            Interval RadiusResidual(double u) => ReadCapRay(u, out var point, out _)
                ? point.LengthSquared() - ((Interval)circle.Radius + setback).Square() : Interval.Whole;

            Interval AzimuthResidual(double w) => ReadNotch(w, out var point, out _) && capRay.Dot(point).Low > 0
                ? normal.Dot(capRay.Cross(point)) : Interval.Whole;
        }

        bool ReadCapRay(double u, out Box3 point, out double minimumSpeed)
        {
            point = default;
            minimumSpeed = 0;
            if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(actual, (Interval)u, 1, out var jet))
                return false;
            var velocity = PlaneVector(jet.First);
            var speed = velocity.ScaledLength();
            minimumSpeed = speed.Low;
            if (!(minimumSpeed > 0))
                return false;
            point = PlaneVector(jet.Position - capCenter) + normal.Cross(velocity) * (side * (Interval)setback) / speed;
            return point.IsFinite;
        }

        bool FindWindow(ParameterInterval domain, double wall, bool forward, double nominalStep, Func<double, Interval> read,
            bool directionPositive, out Interval root)
        {
            root = default;
            if (!(nominalStep > 0 && double.IsFinite(nominalStep)) || !ChamferMitreSign(read(wall), !directionPositive))
                return false;
            var direction = forward ? 1 : -1;
            var previous = wall;
            for (var scale = 0; scale < 16; ++scale)
            {
                token.ThrowIfCancellationRequested();
                var step = Math.ScaleB(nominalStep, scale - 3);
                var candidate = Math.Clamp(wall + direction * step, domain.Min, domain.Max);
                var value = read(candidate);
                if (ChamferMitreSign(value, directionPositive))
                {
                    var search = new Interval(Math.Min(previous, candidate), Math.Max(previous, candidate));
                    return TryIsolateChamferMitreRoot(search, forward == directionPositive, read, out root);
                }
                if (ChamferMitreSign(value, !directionPositive))
                    previous = candidate;
                if (candidate == (forward ? domain.Max : domain.Min))
                    break;
            }
            return false;
        }

        static ParameterInterval CapWindow(Interval root, double wall, ParameterInterval domain, int localDivisor)
        {
            var room = Math.Max(root.High - root.Low, Math.Abs(ChamferMitreMid(root) - wall) / localDivisor);
            return new(Math.Max(domain.Min, root.Low - room), Math.Min(domain.Max, root.High + room));
        }

        bool ReadNotch(Interval w, out Box3 point, out Box3 tangent)
        {
            point = tangent = default;
            if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(notch, w, 1, out var jet))
                return false;
            point = PlaneVector(jet.Position - capCenter);
            tangent = PlaneVector(jet.First);
            return point.IsFinite && tangent.IsFinite;
        }

        Box3 PlaneVector(Box3 vector) => vector - normal * normal.Dot(vector);
    }

    internal static bool MatchesUprightChamferDefinition(ChamferSurface3d supplied, ChamferSurface3d canonical) =>
        ReferenceEquals(supplied.Leader, canonical.Leader) && supplied.Domain == canonical.Domain &&
        supplied.Tolerance == canonical.Tolerance && supplied.Sizes == canonical.Sizes &&
        MatchesUprightChamferSupport(supplied.First, canonical.First) && MatchesUprightChamferSupport(supplied.Second, canonical.Second) &&
        MatchesUprightChamferSeed(supplied.FirstSeed, canonical.FirstSeed) && MatchesUprightChamferSeed(supplied.SecondSeed, canonical.SecondSeed);

    private static bool MatchesUprightChamferSupport(RollingBallSupport supplied, RollingBallSupport canonical) =>
        canonical.SignedOffset != 0 && supplied.SignedOffset == canonical.SignedOffset &&
        supplied.SplineKind == canonical.SplineKind && supplied.ContinuedSides == canonical.ContinuedSides &&
        supplied.ConeAxis == canonical.ConeAxis && (ReferenceEquals(supplied.Surface, canonical.Surface) ||
            ((supplied.Surface, canonical.Surface) switch
            {
                (BSplineSurface a, BSplineSurface b) => SurfaceIntersections.HaveIdenticalSplineCharts(a, b),
                (PlanarSurface3d a, PlanarSurface3d b) => a.Origin == b.Origin && a.AxisU == b.AxisU &&
                    a.AxisV == b.AxisV && a.DefiningPoints == b.DefiningPoints,
                _ => false,
            }));

    private static bool MatchesUprightChamferSeed(ICurve2d supplied, ICurve2d canonical) => ReferenceEquals(supplied, canonical) ||
        supplied is BSplineCurve2d a && canonical is BSplineCurve2d b && a.Degree == b.Degree &&
        a.Knots.SequenceEqual(b.Knots) && a.ControlPoints.SequenceEqual(b.ControlPoints);

    private readonly record struct ChamferMitreCubic(ParameterInterval Domain, Box3 Origin, Box3 A, Box3 B, Box3 C)
    {
        private Interval Width => ((Interval)Domain.Max).TightSubtract(Domain.Min);

        internal Box3 ThirdDerivative => C * 6 / (Width.Square() * Width);

        internal bool TryRead(Interval u, out SurfaceCertification.GapCurveJet jet)
        {
            jet = default;
            if (!Domain.Contains(u.Low) || !Domain.Contains(u.High))
                return false;
            var width = Width;
            var local = (u - Domain.Min) / width;
            var point = Origin + (A + (B + C * local) * local) * local;
            var velocity = (A + (B * 2 + C * (3 * local)) * local) / width;
            var acceleration = (B * 2 + C * (6 * local)) / width.Square();
            jet = new(point, velocity, acceleration);
            return point.IsFinite && velocity.IsFinite && acceleration.IsFinite;
        }
    }

    private static bool TryReadChamferMitreCubic(BSplineCurve curve, ParameterInterval domain, out ChamferMitreCubic cubic)
    {
        cubic = default;
        if (!CertifiedCurveSegments.TryRead(curve, domain, false, 0, out var nets) || nets.Count != 1 ||
            nets[0] is not [var a, var b, var c, var d] || nets[0].Any(control => control.Weight != (Interval)1))
            return false;
        // Form the derivative polynomial from enclosed Bézier control differences before ranging it over the bank.
        // This keeps the near-cancelling absolute positions out of the velocity and acceleration enclosures.
        var origin = a.Project();
        var first = b.Project() - origin;
        var second = c.Project() - b.Project();
        var third = d.Project() - c.Project();
        cubic = new(domain, origin, first * 3, (second - first) * 3, third - second * 2 + first);
        return true;
    }

    private static bool ReadChamferMitreSmoothReference(BSplineCurve source, ParameterInterval range, double wall,
        out BSplineCurve smooth, out double positionDebit, out double derivativeDebit)
    {
        smooth = source;
        positionDebit = derivativeDebit = 0;
        var knots = source.Knots.ToArray().Where(knot => source.DomainStart <= knot && knot <= source.DomainEnd).Distinct().ToArray();
        var inside = knots.Where(knot => range.Min < knot && knot < range.Max).ToArray();
        if (inside.Length == 0)
            return true;
        if (inside is not [var bank] || wall != range.Max || wall - bank > range.Length / 32)
            return false;
        var reference = source.Extract(new(range.Min, bank)).ExtendToParameter(wall);
        smooth = reference;
        var index = Array.IndexOf(knots, bank);
        if (index <= 0 || index + 1 >= knots.Length ||
            !TryReadChamferMitreCubic(source, new(knots[index - 1], bank), out var left) ||
            !TryReadChamferMitreCubic(source, new(bank, knots[index + 1]), out var right) ||
            !TryReadChamferMitreCubic(reference, range, out var continued) || !continued.TryRead(bank, out var atBank))
            return false;
        return Compare(left, new(range.Min, bank), out var p0, out var d0) && Compare(right, new(bank, wall), out var p1, out var d1) &&
            double.IsFinite(positionDebit = Math.Max(p0, p1)) && double.IsFinite(derivativeDebit = Math.Max(d0, d1));

        bool Compare(ChamferMitreCubic actual, ParameterInterval portion, out double position, out double derivative)
        {
            position = derivative = 0;
            if (!actual.Domain.Contains(portion.Min) || !actual.Domain.Contains(portion.Max) || !actual.TryRead(bank, out var original))
                return false;
            // Subtract the jets in the two parent polynomials at the bank before ranging their difference.
            // Differentiating new controls on the tiny collar amplifies the rounding of the absolute positions.
            var delta = new Interval(portion.Min, portion.Max) - bank;
            var a = original.Position - atBank.Position;
            var b = original.First - atBank.First;
            var c = original.Second - atBank.Second;
            var d = actual.ThirdDerivative - continued.ThirdDerivative;
            position = (a + (b + (c / 2 + d * (delta / 6)) * delta) * delta).ScaledLength().High;
            derivative = (b + (c + d * (delta / 2)) * delta).ScaledLength().High;
            return true;
        }
    }

    private static bool TryIsolateChamferMitreRoot(Interval initial, bool increasing, Func<double, Interval> read, out Interval root)
    {
        root = initial;
        if (!ChamferMitreSign(read(root.Low), !increasing) || !ChamferMitreSign(read(root.High), increasing))
            return false;
        for (var i = 0; i < 44; ++i)
        {
            var middle = ChamferMitreMid(root);
            if (!(middle > root.Low && middle < root.High))
                break;
            var value = read(middle);
            if (!(value.Low > 0 || value.High < 0))
                break;
            root = (value.Low > 0) == increasing ? new(root.Low, middle) : new(middle, root.High);
        }
        return true;
    }

    private static bool ChamferMitreSign(Interval value, bool positive) => value.IsFinite && (positive ? value.Low > 0 : value.High < 0);
    private static bool ContainsChamferMitreRoot(Interval outer, Interval inner) => outer.Low <= inner.Low && inner.High <= outer.High;
    private static double ChamferMitreMid(Interval i) => double.Lerp(i.Low, i.High, .5);
    private static Interval PadChamferMitreRoot(Interval range, Interval domain)
    {
        var allowance = Math.Max(1e-10, .8 * (range.High - range.Low));
        return new(Math.Max(domain.Low, range.Low - allowance), Math.Min(domain.High, range.High + allowance));
    }
}
