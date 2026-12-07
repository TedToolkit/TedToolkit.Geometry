// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trim contact insertion in intersect/curve_class/p5.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record DeferredTrimSpan(FaceCutGuide Guide, BrepFaceCurveInterval Part, BSplineCurve Uv, Bounds3d Bounds, int Order)
    {
        internal SortedSet<double> Contacts { get; } = [];
        internal List<ParameterInterval> Covered { get; } = [];
    }

    private List<(FaceCutGuide Guide, BrepFaceCurveInterval Part)> ReadDeferredTrimSpans(BrepFaceId face,
        List<FaceCutGuide> deferred, double resolution, double tolerance, CancellationToken cancellationToken)
    {
        var spans = new List<DeferredTrimSpan>();
        foreach (var guide in deferred)
            foreach (var part in ClassifyFaceCurve(face, guide.Trace, tolerance, cancellationToken).Intervals)
            {
                if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior ||
                    part.Start.Classification.Location == BrepFacePointLocation.Outside ||
                    part.End.Classification.Location == BrepFacePointLocation.Outside ||
                    guide.Installed.Any(range => range.Contains(part.Midpoint.Parameter)))
                    continue;
                var curve = guide.Trace.ParameterCurve.Extract(part.Parameters);
                var bounds = Bounds3d.Empty;
                foreach (var point in curve.ControlPoints)
                    bounds = bounds.Include(point);
                spans.Add(new(guide, part, curve, bounds, spans.Count));
            }

        var byX = spans.OrderBy(span => span.Bounds.Min.X).ToArray();
        for (var i = 0; i < byX.Length; i++)
        {
            var first = byX[i];
            for (var j = i + 1; j < byX.Length && byX[j].Bounds.Min.X <= first.Bounds.Max.X + resolution; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var second = byX[j];
                if (ReferenceEquals(first.Guide, second.Guide) || first.Bounds.IsDisjointFrom(second.Bounds, resolution))
                    continue;
                if (ReferenceEquals(first.Uv, second.Uv))
                {
                    var range = first.Part.Parameters;
                    AddOverlap(first, second, new(range, range.Min, range.Max, 0));
                    continue;
                }
                var intersections = first.Uv.IntersectCurve(second.Uv, resolution);
                foreach (var hit in intersections.Points)
                {
                    var a = first.Guide.Spatial.Evaluate(hit.FirstParameter, hit.FirstSide);
                    var b = second.Guide.Spatial.Evaluate(hit.SecondParameter, hit.SecondSide);
                    if (a.OffsetFrom(b).Length <= tolerance)
                    {
                        AddContact(first, hit.FirstParameter);
                        AddContact(second, hit.SecondParameter);
                    }
                }
                foreach (var overlap in intersections.LinearOverlaps)
                    AddOverlap(first, second, overlap);
                foreach (var overlap in intersections.CurvedOverlaps)
                    AddOverlap(first, second, overlap);
            }
        }

        var result = new List<(FaceCutGuide Guide, BrepFaceCurveInterval Part)>();
        foreach (var span in spans)
        {
            if (span.Contacts.Count == 0)
            {
                if (!span.Covered.Any(range => range.Contains(span.Part.Midpoint.Parameter)))
                    result.Add((span.Guide, span.Part));
                continue;
            }
            var start = span.Part.Start;
            foreach (var contact in span.Contacts)
            {
                var end = ReadStation(span.Guide.Trace, contact, SplineKnotSide.Left);
                AppendSpan(end);
                start = end with { Side = SplineKnotSide.Right };
            }
            AppendSpan(span.Part.End);

            void AppendSpan(BrepFaceCurveStation end)
            {
                var middle = ReadStation(span.Guide.Trace, double.Lerp(start.Parameter, end.Parameter, .5), SplineKnotSide.Right);
                if (!span.Covered.Any(range => range.Contains(middle.Parameter)))
                    result.Add((span.Guide, new(start, middle, end)));
            }
        }
        return result;

        void AddOverlap(DeferredTrimSpan first, DeferredTrimSpan second, SplineCurveOverlap overlap)
        {
            var firstRange = overlap.FirstParameters;
            var secondRange = new ParameterInterval(Math.Min(overlap.SecondStartParameter, overlap.SecondEndParameter),
                Math.Max(overlap.SecondStartParameter, overlap.SecondEndParameter));
            var reversed = overlap.SecondStartParameter > overlap.SecondEndParameter;
            if (!Meets(0) || !Meets(.5) || !Meets(1))
                return;

            AddContact(first, firstRange.Min);
            AddContact(first, firstRange.Max);
            AddContact(second, secondRange.Min);
            AddContact(second, secondRange.Max);
            // Keep a single traversal in a coincident run, using the earliest supplied guide as its geometry.
            if (first.Order < second.Order)
                second.Covered.Add(secondRange);
            else
                first.Covered.Add(firstRange);

            bool Meets(double fraction)
            {
                var a = first.Guide.Spatial.Evaluate(firstRange.Evaluate(fraction), fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                var other = reversed ? 1 - fraction : fraction;
                var b = second.Guide.Spatial.Evaluate(secondRange.Evaluate(other), other == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                return a.OffsetFrom(b).Length <= tolerance;
            }
        }

        static void AddContact(DeferredTrimSpan span, double parameter)
        {
            var range = span.Part.Parameters;
            var parameterEpsilon = 64 * (double.BitIncrement(1d) - 1) * Math.Max(range.MaximumMagnitude, range.Length);
            if (parameter - range.Min > parameterEpsilon && range.Max - parameter > parameterEpsilon &&
                span.Contacts.GetViewBetween(parameter - parameterEpsilon, parameter + parameterEpsilon).Count == 0)
                span.Contacts.Add(parameter);
        }

        static BrepFaceCurveStation ReadStation(CurveOnSurface trace, double parameter, SplineKnotSide side) =>
            new(parameter, side, trace.EvaluateUv(parameter, side), new(BrepFacePointLocation.Interior));
    }
}
