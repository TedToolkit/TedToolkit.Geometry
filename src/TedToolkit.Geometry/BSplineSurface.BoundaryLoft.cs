// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the positional single-family path and chord_params in solidcore/src/nurbs/network.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static GordonNetworkSurface CreateBoundaryLoft(ReadOnlySpan<BoundaryNetworkCurve> source, bool alongU,
        double crossingTolerance, double fitTolerance, CancellationToken cancellationToken)
    {
        var name = alongU ? "curvesAlongU" : "curvesAlongV";
        var curves = ReadBoundaryNetworkFamily(source, crossingTolerance, name, out var gap);
        var apex = -1;
        for (var i = 0; i < curves.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (source[i].EndCondition is not null && i > 0 && i + 1 < curves.Length)
                throw Refuse(GordonNetworkFailure.ConditionPlacement, i);
            if (source[i].IsCollapsedPoint)
            {
                if (apex >= 0 || i > 0 && i + 1 < curves.Length)
                    throw Refuse(GordonNetworkFailure.CollapsedSidePlacement, i);
                apex = i;
            }
            else if (i > 0 && !source[i - 1].IsCollapsedPoint && ReversesBoundarySection(curves[i - 1], curves[i]))
            {
                curves[i] = curves[i].Reverse();
            }
        }

        RejectPartialEndMeetings(0);
        RejectPartialEndMeetings(1);
        var sites = ReadBoundaryLoftSites(curves, apex, alongU, cancellationToken);
        var loftAxis = alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var first = source[0].EndCondition;
        var last = source[^1].EndCondition;
        var surface = first is null && last is null ? CreateLoft(curves, new(Axis: loftAxis), sites).Surface :
            FitConditionedBoundaryLoft(curves, sites, first, last, alongU, crossingTolerance, cancellationToken);
        var deviation = 0d;
        for (var i = 0; i < curves.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = alongU ? surface.CreateIsoCurveAtV(sites[i]) : surface.CreateIsoCurveAtU(sites[i]);
            deviation = Math.Max(deviation, curves[i].GetCertifiedDeviationBound(section));
        }
        var bound = AddBoundaryGap(deviation, gap, fitTolerance);
        return alongU ? new(surface, bound, [0, 1], [.. sites], false) : new(surface, bound, [.. sites], [0, 1], false);

        GordonNetworkException Refuse(GordonNetworkFailure reason, int index) => BoundaryLoftRefusal(reason, alongU, index);

        void RejectPartialEndMeetings(double parameter)
        {
            var endPoints = Array.ConvertAll(curves, curve => curve.Evaluate(parameter));
            var reference = endPoints[0];
            if (Array.TrueForAll(endPoints, point => point.OffsetFrom(reference).Length <= crossingTolerance))
                return;
            for (var i = 1; i < endPoints.Length; i++)
                if (endPoints[i].OffsetFrom(endPoints[i - 1]).Length <= crossingTolerance)
                    throw BoundaryLoftRefusal(GordonNetworkFailure.MeetingSectionEnds, alongU, i - 1, meetingCurveIndex: i);
        }
    }

    private static double[] ReadBoundaryLoftSites(BSplineCurve[] curves, int apex, bool alongU, CancellationToken cancellationToken)
    {
        const int samples = 33;
        var stations = new double[curves.Length];
        Span<Point3d> previous = stackalloc Point3d[samples];
        Span<Point3d> current = stackalloc Point3d[samples];
        ReadBoundaryLoftSamples(curves[0], apex == 0, previous, cancellationToken);
        for (var i = 1; i < curves.Length; i++)
        {
            ReadBoundaryLoftSamples(curves[i], i == apex, current, cancellationToken);
            var chord = 0d;
            for (var j = 0; j < samples; j++)
                chord += current[j].OffsetFrom(previous[j]).Length / samples;
            if (!(chord > 1e-9))
                throw BoundaryLoftRefusal(GordonNetworkFailure.CoincidentSections, alongU, i - 1);
            stations[i] = stations[i - 1] + chord;
            if (!(stations[i] > stations[i - 1] && double.IsFinite(stations[i])))
                throw new ArithmeticException("A boundary section site cannot be represented.");
            current.CopyTo(previous);
        }
        var total = stations[^1];
        for (var i = 1; i < stations.Length; i++)
            stations[i] /= total;
        RequireNetworkOrder(stations);
        return stations;
    }

    private static void ReadBoundaryLoftSamples(BSplineCurve curve, bool point, Span<Point3d> samples, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var start = curve.DomainStart;
        samples[0] = curve.Evaluate(start);
        if (point)
        {
            samples.Fill(samples[0]);
            return;
        }
        samples[^1] = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        var length = curve.GetArcLength();
        for (var i = 1; i < samples.Length - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var at = curve.FindParameterAtArcLength(start, length * (i / (samples.Length - 1d))).Parameter;
            samples[i] = curve.Evaluate(at);
        }
    }

    private static bool ReversesBoundarySection(BSplineCurve previous, BSplineCurve next)
    {
        var a = previous.Evaluate(0);
        var b = previous.Evaluate(1);
        var p = next.Evaluate(0);
        var q = next.Evaluate(1);
        return a.OffsetFrom(p).Length + b.OffsetFrom(q).Length > a.OffsetFrom(q).Length + b.OffsetFrom(p).Length;
    }

    private static GordonNetworkException BoundaryLoftRefusal(GordonNetworkFailure reason, bool alongU, int index,
        int? meetingCurveIndex = null) => alongU
        ? new(reason, uCurveIndex: index) { MeetingCurveIndex = meetingCurveIndex }
        : new(reason, vCurveIndex: index) { MeetingCurveIndex = meetingCurveIndex };
}
