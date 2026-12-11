// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Section mitres for blend.rs::a_round_meeting_a_short_rib_s_end_reads_back.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ShortRibMeetingSide(RationalRoundPatch Root, RationalRoundPatch End, BSplineSurface Shallow,
        BSplineSurface Steep, ConicalNotchTurnTrace BetweenRounds, ConicalNotchTurnTrace OnShallow, ConicalNotchTurnTrace OnSteep);

    internal static bool TryPrepareShortRibMeeting(Brep body, BrepEdgeId rootId, BrepEdgeId endId, BrepFaceId steepId,
        double radius, double budget, CancellationToken token, [NotNullWhen(true)] out ShortRibMeetingSide? side)
    {
        side = null;
        token.ThrowIfCancellationRequested();
        if (!(radius > 32 * budget && double.IsFinite(radius) && budget > 0) ||
            (uint)rootId.Index >= (uint)body.Edges.Length || (uint)endId.Index >= (uint)body.Edges.Length ||
            (uint)steepId.Index >= (uint)body.Faces.Length)
            return false;
        try
        {
            var rootEdge = body.GetEdge(rootId);
            var endEdge = body.GetEdge(endId);
            if (rootEdge.StartVertex is not { } first || rootEdge.EndVertex is not { } last || first == last ||
                (endEdge.StartVertex == first || endEdge.EndVertex == first) ==
                (endEdge.StartVertex == last || endEdge.EndVertex == last) ||
                !body.TryTraceRollingBallSpine(rootId, radius, out var rootSpine, budget / 16) ||
                !body.TryTraceRollingBallSpine(endId, radius, out var endSpine, budget / 16) ||
                rootSpine.FirstFace != endSpine.FirstFace || rootSpine.SecondFace == endSpine.SecondFace ||
                steepId == rootSpine.FirstFace || steepId == rootSpine.SecondFace || steepId == endSpine.SecondFace ||
                !rootSpine.TryEvaluate(rootEdge.Interval.Midpoint, out var rootMid) ||
                !rootSpine.TryCreateToroidalRoundSheet(rootEdge.Interval, budget, out var sector) ||
                sector.Faces[0].SurfaceLabel is not TorusFaceLabel torus ||
                !endSpine.TryEvaluate(endEdge.Interval.Min, out var start) ||
                !endSpine.TryEvaluate(endEdge.Interval.Midpoint, out var middle) ||
                !endSpine.TryEvaluate(endEdge.Interval.Max, out var finish))
                return false;
            var frame = torus.Frame;
            var common = body.GetFace(rootSpine.FirstFace).NurbsForm;
            var shallow = body.GetFace(rootSpine.SecondFace).NurbsForm;
            var steep = body.GetFace(steepId).NurbsForm;
            var cap = body.GetFace(endSpine.SecondFace).NurbsForm;
            if (!AffineSurfaceChart.TryCreate(cap, out _) ||
                !ReadSide(shallow, out var shallowLine) || !ReadSide(steep, out var steepLine) ||
                common.RecognizeAnalyticSupport(0) is not ConeSurface3d stock || !common.LiesOnAnalyticSupport(stock))
                return false;
            var a = Contact(common, BlendSupportKind.Cone, rootMid.FirstParameters, rootMid.Center);
            var b = Contact(shallow, BlendSupportKind.Cone, rootMid.SecondParameters, rootMid.Center);
            var rootDefinition = new ExactRoundFaceLabel(ExactRoundClass.Circle, a, b, radius, rootMid.Center, budget,
                false, false, null, new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.Revolution);
            var root = ExtendSector(sector.Faces[0].NurbsForm);
            if (!CertifyExactRoundForm(rootDefinition, root))
                return false;
            var endA = Contact(common, BlendSupportKind.Cone, middle.FirstParameters, middle.Center);
            var endB = Contact(cap, BlendSupportKind.Plane, middle.SecondParameters, middle.Center);
            if (!TryBuildExactRationalRound(endA, endB, start, middle, finish, false, radius, budget, false, out var initial) ||
                initial.Definition is not { Class: ExactRoundClass.Conic, Leader: BSplineCurve leader })
                return false;
            // The mitre can lie beyond the sharp guide. Rebuild the entire canal on its extended offset conic
            // so that its stored leader map certifies every span of the new form on strict record readback.
            var extra = (leader.DomainEnd - leader.DomainStart) / 8;
            var extended = leader.ExtendToParameter(leader.DomainStart - extra).ExtendToParameter(leader.DomainEnd + extra);
            if (!TryBuildExactRationalRound(endA, endB, start with { Center = extended.Evaluate(extended.DomainStart) }, middle,
                    finish with { Center = extended.Evaluate(extended.DomainEnd) }, false, radius, budget, false, out var end))
                return false;
            shallow = ExtendSector(shallow);
            steep = ExtendSector(steep);
            var contact = Between(1);
            if (contact is not { } p ||
                !Fit(Between, root, out var between) ||
                !Fit(t => OnCone(shallow, shallowLine, double.Lerp(p.Second.Y, end.Surface.DomainV.End, t)), shallow, out var onShallow) ||
                !Fit(t => OnCone(steep, steepLine, end.Surface.ActiveSurfaceBounds.V.Evaluate(t)), steep, out var onSteep))
                return false;
            side = new(new(root, rootDefinition), end, shallow, steep, between, onShallow, onSteep);
            return true;

            bool Fit(Func<double, ConicalTurnStation?> sample, BSplineSurface firstForm,
                [NotNullWhen(true)] out ConicalNotchTurnTrace? trace)
            {
                trace = null;
                if (sample(0) is not { } firstStation || sample(1) is not { } lastStation)
                    return false;
                // The two rational spine spans have distinct U clocks. End a UV piece exactly at each
                // crossed knot so the Bernstein proof uses the same one-sided patch as the real trace.
                var low = Math.Min(firstStation.Second.X, lastStation.Second.X);
                var high = Math.Max(firstStation.Second.X, lastStation.Second.X);
                var split = new SortedDictionary<double, double> { [0] = firstStation.Second.X, [1] = lastStation.Second.X };
                var endForm = end.Surface;
                foreach (var knot in endForm.KnotsU.ToArray().Distinct())
                {
                    if (!(low < knot && knot < high))
                        continue;
                    var at = Solve(new(0, 1), t => sample(t) is { } s ? s.Second.X - knot : double.NaN);
                    if (!(at > 0 && at < 1) || !split.TryAdd(at, knot))
                        return false;
                }
                if (split.Count == 2)
                    return TryFitConicalTurnTrace(sample, firstForm, endForm, firstForm.ActiveSurfaceBounds.U, budget, token, out trace);
                var partition = split.ToArray();
                List<double> breaks = [0];
                List<Point3d> model = [];
                List<Point2d> firstTrims = [], secondTrims = [];
                var firstGap = 0d;
                var secondGap = 0d;
                for (var i = 1; i < partition.Length; i++)
                {
                    var from = partition[i - 1];
                    var to = partition[i];
                    var interior = (from.Value + to.Value) * .5;
                    var chart = new ParameterInterval(endForm.KnotsU.ToArray().Last(k => k < interior),
                        endForm.KnotsU.ToArray().First(k => k > interior));
                    var restricted = endForm.Extract(new Bounds2d(chart, endForm.ActiveSurfaceBounds.V));
                    if (!TryFitConicalTurnTrace(LocalStation, firstForm, restricted, firstForm.ActiveSurfaceBounds.U, budget, token, out var piece))
                        return false;
                    var skip = i == 1 ? 0 : 1;
                    model.AddRange(piece.Curve.ControlPoints[skip..]);
                    firstTrims.AddRange(piece.FirstTrim.ControlPoints[skip..]);
                    secondTrims.AddRange(piece.SecondTrim.ControlPoints[skip..]);
                    foreach (var knot in piece.Curve.Knots.ToArray().Distinct().Where(k => k > 0))
                        breaks.Add(double.Lerp(from.Key, to.Key, knot));
                    firstGap = Math.Max(firstGap, piece.FirstLift);
                    secondGap = Math.Max(secondGap, piece.SecondLift);

                    ConicalTurnStation? LocalStation(double t)
                    {
                        var station = sample(double.Lerp(from.Key, to.Key, t));
                        if (station is not { } s)
                            return null;
                        var u = t == 0 ? from.Value : t == 1 ? to.Value : s.Second.X;
                        return chart.Contains(u) ? s with { Second = new(u, s.Second.Y) } : null;
                    }
                }
                var knots = SurfaceIntersections.ClampedKnots(breaks, 3);
                trace = new(new(3, model.ToArray(), knots), new(3, firstTrims.ToArray(), knots),
                    new(3, secondTrims.ToArray(), knots), firstGap, secondGap);
                return true;
            }

            ExactRoundContact Contact(BSplineSurface form, BlendSupportKind kind, Point2d uv, Point3d center)
            {
                var (point, du, dv) = form.EvaluateWithDerivatives(uv.X, uv.Y);
                return new(kind, form, uv, Math.CopySign(radius, center.OffsetFrom(point).Dot(du.Cross(dv))));
            }

            double Height(Point3d point) => point.OffsetFrom(frame.Origin).Dot(frame.ZAxis);
            double Rho(Point3d point)
            {
                var d = point.OffsetFrom(frame.Origin);
                return double.Hypot(d.Dot(frame.XAxis), d.Dot(frame.YAxis));
            }

            bool ReadSide(BSplineSurface form, out (double Height, double Radius, double Slope, double LastHeight) line)
            {
                line = default;
                if (form is not { DegreeU: 2, ControlPointCountU: 3, DegreeV: 1, ControlPointCountV: 2 } ||
                    form.RecognizeAnalyticSupport(0) is not ConeSurface3d cone || !form.LiesOnAnalyticSupport(cone))
                    return false;
                var firstPt = form.Evaluate(form.DomainU.Start, form.DomainV.Start);
                var lastPt = form.Evaluate(form.DomainU.Start, form.DomainV.End);
                var h = Height(firstPt);
                var delta = Height(lastPt) - h;
                var slope = (Rho(lastPt) - Rho(firstPt)) / delta;
                if (!(Math.Abs(delta) > budget && double.IsFinite(slope)) ||
                    cone.Frame.ZAxis.Cross(frame.ZAxis).Length * (1 + Rho(firstPt) + Math.Abs(delta)) > budget / 16)
                    return false;
                line = (h, Rho(firstPt), slope, Height(lastPt));
                return true;
            }

            ConicalTurnStation? Between(double t)
            {
                var v = root.ActiveSurfaceBounds.V.Evaluate(t);
                var onSection = root.Evaluate(root.DomainU.Start, v);
                var h = Height(onSection);
                var wantedRadius = Rho(onSection);
                double EndU(double w) => Solve(end.Surface.ActiveSurfaceBounds.U, u => Height(end.Surface.Evaluate(u, w)) - h);
                double EndGap(double w)
                {
                    var u = EndU(w);
                    return double.IsFinite(u) ? Rho(end.Surface.Evaluate(u, w)) - wantedRadius : double.NaN;
                }
                // At the common frustum contact the residual has a double zero. Use the known cone-contact rail.
                var w = t == 0 ? end.Surface.DomainV.Start : Solve(end.Surface.ActiveSurfaceBounds.V, EndGap);
                if (!double.IsFinite(w) || !double.IsFinite(EndU(w)))
                    return null;
                var u = EndU(w);
                var point = end.Surface.Evaluate(u, w);
                return Drop(root, v, point, new(u, w));
            }

            ConicalTurnStation? OnCone(BSplineSurface form, (double Height, double Radius, double Slope, double LastHeight) line, double w)
            {
                var u = Solve(end.Surface.ActiveSurfaceBounds.U, at =>
                {
                    var p = end.Surface.Evaluate(at, w);
                    return Rho(p) - Math.FusedMultiplyAdd(Height(p) - line.Height, line.Slope, line.Radius);
                });
                if (!double.IsFinite(u))
                    return null;
                var point = end.Surface.Evaluate(u, w);
                var t = (Height(point) - line.Height) / (line.LastHeight - line.Height);
                return t is >= 0 and <= 1 ? Drop(form, form.ActiveSurfaceBounds.V.Evaluate(t), point, new(u, w)) : null;
            }

            ConicalTurnStation? Drop(BSplineSurface form, double v, Point3d point, Point2d onEnd)
            {
                var d = point.OffsetFrom(frame.Origin);
                var x = d.Dot(frame.XAxis);
                var y = d.Dot(frame.YAxis);
                var u = Solve(form.ActiveSurfaceBounds.U, at =>
                {
                    var ray = form.Evaluate(at, v).OffsetFrom(frame.Origin);
                    return x * ray.Dot(frame.YAxis) - y * ray.Dot(frame.XAxis);
                });
                return double.IsFinite(u) && form.Evaluate(u, v).OffsetFrom(point).Length < budget / 4
                    ? new(point, new(u, v), onEnd) : null;
            }
        }
        catch (Exception e) when (e is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static BSplineSurface ExtendSector(BSplineSurface form)
        {
            var (low, high) = form.DomainU;
            var extra = (high - low) / 2;
            return form.ContinueEndpointSpanTo(low - extra, SurfaceParameterAxis.U)
                .ContinueEndpointSpanTo(high + extra, SurfaceParameterAxis.U);
        }

        static double Solve(ParameterInterval range, Func<double, double> gap)
        {
            var lo = range.Min;
            var hi = range.Max;
            var a = gap(lo);
            var b = gap(hi);
            if (!double.IsFinite(a) || !double.IsFinite(b) || Math.Sign(a) == Math.Sign(b))
                return double.NaN;
            if (a == 0 || b == 0)
                return a == 0 ? lo : hi;
            for (var i = 0; i < 54; i++)
            {
                var mid = double.Lerp(lo, hi, .5);
                if (mid == lo || mid == hi)
                    break;
                var g = gap(mid);
                if (!double.IsFinite(g))
                    return double.NaN;
                if (g == 0)
                    return mid;
                if (Math.Sign(g) == Math.Sign(a))
                    lo = mid;
                else
                    hi = mid;
            }
            return double.Lerp(lo, hi, .5);
        }
    }
}
