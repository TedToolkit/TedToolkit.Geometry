// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_NORMALIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A common-normal witness pair or a continuous family of common-normal pairs.</summary>
/// <param name="Start">The isolated pair or the first pair of a range.</param>
/// <param name="End">The final pair of a range. The second parameter can decrease.</param>
/// <param name="Distance">The three-dimensional distance between the witnesses.</param>
/// <param name="HasIndependentParameters">Whether both parameters can vary independently across the range.</param>
public readonly record struct CurvePairNormal(CurvePairWitness Start, CurvePairWitness End, double Distance,
    bool HasIndependentParameters = false)
{
    /// <summary>Gets whether at least one parameter spans a range.</summary>
    public bool IsRange => Start.FirstParameter != End.FirstParameter || Start.SecondParameter != End.SecondParameter;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds stationary point pairs whose connecting displacement is perpendicular to both spline tangents.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <param name="nearestOnly">Whether to keep only the nearest common normal, breaking ties by parameter order.</param>
    /// <returns>Point pairs and continuous ranges ordered by distance and then by their start parameters.</returns>
    /// <remarks>Zero-distance intersections satisfy both perpendicularity equations. Each endpoint is tested
    /// against its inward tangent. Range endpoints bound the correspondence between the two parameters.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairNormal[] FindCommonNormals(BSplineCurve other, ParameterInterval? interval = null,
        ParameterInterval? otherInterval = null, bool nearestOnly = false)
        => FindPairExtrema(other, null, new(0, null, nearestOnly, CurvePairObjective.Normal),
            interval, otherInterval).Select(hit => new CurvePairNormal(hit.Start, hit.End, hit.Distance,
                hit.HasIndependentParameters)).ToArray();

    private sealed partial class CurvePairExtremumSearch
    {
        private static bool IsNormal(IntersectionSpan a, IntersectionSpan b, double u, double v)
        {
            var offset = a.Hull.Curve.Evaluate(u).OffsetFrom(b.Hull.Curve.Evaluate(v));
            var floor = Roundoff * Math.Max(1, offset.Length);
            return Math.Abs(UnitSlope(offset, NormalTangent(a, u))) <= floor &&
                Math.Abs(UnitSlope(offset, NormalTangent(b, v))) <= floor;
        }

        public static Vector3d NormalTangent(IntersectionSpan span, double parameter)
        {
            if (span.IsPoint)
                return span.Source.EvaluateWithDerivative(span.Domain.Min, span.Side(parameter)).Derivative;

            var tangent = Jet(span, parameter).FirstDerivative;
            if (tangent != default || parameter is > 0 and < 1)
                return tangent;

            var controls = span.Hull.Curve.ControlPoints;
            var endpoint = parameter == 0 ? controls[0] : controls[^1];
            for (var i = 1; i < controls.Length; i++)
            {
                var control = parameter == 0 ? controls[i] : controls[^(i + 1)];
                var edge = control.OffsetFrom(endpoint);
                if (edge != default)
                    return edge;
            }
            return default;
        }

        private void SearchNormalBoundaryRange(IntersectionSpan a, IntersectionSpan b, bool firstFixed,
            double parameter, ParameterInterval range)
        {
            var fixedSpan = firstFixed ? a : b;
            var freeSpan = firstFixed ? b : a;
            if (!NormalTangent(fixedSpan, parameter).TryNormalizeDirection(out var tangent))
            {
                AddCandidate(range);
                return;
            }

            var origin = fixedSpan.Hull.Curve.Evaluate(parameter);
            foreach (var hit in freeSpan.Hull.Curve.IntersectPlane(new(origin, tangent), range, Roundoff))
                AddCandidate(hit.Parameters);

            void AddCandidate(ParameterInterval normalRange)
            {
                if (firstFixed)
                    AddRange(a, b, parameter, normalRange.Min, parameter, normalRange.Max);
                else
                    AddRange(a, b, normalRange.Min, parameter, normalRange.Max, parameter);
            }
        }

        private void AddLineNormalRanges(IntersectionSpan a, IntersectionSpan b, bool firstLinear, ParameterInterval range)
        {
            var line = (firstLinear ? a : b).Hull;
            var curve = (firstLinear ? b : a).Hull.Curve;
            foreach (var (lineStart, lineEnd, curveStart, curveEnd) in ClipLineProjectionRanges(line, curve, range, Roundoff))
            {
                if (firstLinear)
                {
                    if (lineStart <= lineEnd)
                        AddRange(a, b, lineStart, curveStart, lineEnd, curveEnd);
                    else
                        AddRange(a, b, lineEnd, curveEnd, lineStart, curveStart);
                }
                else
                    AddRange(a, b, curveStart, lineStart, curveEnd, lineEnd);
            }
        }

        public static IEnumerable<(double LineStart, double LineEnd, double CurveStart, double CurveEnd)> ClipLineProjectionRanges(
            IntersectionHull line, BSplineCurve curve, ParameterInterval range, double roundoff)
        {
            var cuts = CoordinateStationaryParameters(curve, line.Unit);
            foreach (var endpoint in new[] { line.Start, line.End })
                foreach (var hit in curve.IntersectPlane(new(endpoint, line.Unit), range, roundoff))
                {
                    cuts.Add(hit.Parameters.Min);
                    cuts.Add(hit.Parameters.Max);
                }

            cuts.Add(range.Min);
            cuts.Add(range.Max);
            var last = range.Min;
            foreach (var parameter in cuts.Where(value => value > range.Min && value <= range.Max))
            {
                var midpoint = last + (parameter - last) / 2;
                var fraction = curve.Evaluate(midpoint).OffsetFrom(line.Start).Dot(line.Unit) / line.Length;
                if (fraction >= -roundoff && fraction <= 1 + roundoff)
                {
                    var left = line.FromChord(line.Project(curve.Evaluate(last).OffsetFrom(line.Start)));
                    var right = line.FromChord(line.Project(curve.Evaluate(parameter).OffsetFrom(line.Start)));
                    yield return (left, right, last, parameter);
                }
                last = parameter;
            }
        }

        private sealed record NormalOverlap(SpanOverlap Range, BSplineCurve FirstTrace, BSplineCurve SecondTrace,
            bool IsAcute, bool IsAffine, Vector3d MonotoneAxis);

        private static NormalOverlap[] BuildNormalOverlaps(IntersectionHull a, IntersectionHull b, List<SpanOverlap> overlaps)
        {
            return overlaps.Select(range =>
            {
                var trace = a.Curve.Extract(range.First).Reparameterize(new(0, 1));
                var paired = b.Curve.Extract(range.Second).Reparameterize(new(0, 1));
                if (range.SecondStart > range.SecondEnd)
                    paired = paired.Reverse();
                var acute = HasAcuteTangents(trace);
                var affine = !acute && HaveMatchingBezierParameterizations(trace, paired, Roundoff);
                var axis = default(Vector3d);
                if (!acute && !affine && trace.ControlPoints[^1].OffsetFrom(trace.ControlPoints[0]).TryNormalizeDirection(out var chord) &&
                    TryMonotoneProjection(trace, chord, out _) && TryMonotoneProjection(paired, chord, out _))
                    axis = chord;
                return new NormalOverlap(range, trace, paired, acute, affine, axis);
            }).ToArray();
        }

        private static bool IsCoveredByNormalOverlap(IntersectionHull a, IntersectionHull b, NormalOverlap overlap)
        {
            var range = overlap.Range;
            if (!a.Domain.IsContainedBy(range.First, Roundoff) || !b.Domain.IsContainedBy(range.Second, Roundoff))
                return false;
            if (overlap.IsAcute)
                return true;
            if (!overlap.IsAffine && overlap.MonotoneAxis == default)
                return false;
            var u0 = Math.Clamp((a.Domain.Min - range.FirstStart) / range.First.Length, 0, 1);
            var u1 = Math.Clamp((a.Domain.Max - range.FirstStart) / range.First.Length, 0, 1);
            var v0 = Math.Clamp((b.Domain.Min - range.SecondStart) / (range.SecondEnd - range.SecondStart), 0, 1);
            var v1 = Math.Clamp((b.Domain.Max - range.SecondStart) / (range.SecondEnd - range.SecondStart), 0, 1);
            var low = Math.Min(v0, v1);
            var high = Math.Max(v0, v1);
            var trace = overlap.FirstTrace;
            if (!overlap.IsAffine)
            {
                var axis = overlap.MonotoneAxis;
                var origin = trace.ControlPoints[0];
                var start = overlap.SecondTrace.Evaluate(low).OffsetFrom(origin).Dot(axis);
                var end = overlap.SecondTrace.Evaluate(high).OffsetFrom(origin).Dot(axis);
                low = FindMonotoneProjectionParameter(trace, axis, start - Roundoff);
                high = FindMonotoneProjectionParameter(trace, axis, end + Roundoff);
            }
            var min = Math.Min(u0, low);
            var max = Math.Max(u1, high);
            return min < max && HasAcuteTangents(trace.Extract(new(min, max)));
        }

        private static bool HasAcuteTangents(BSplineCurve trace)
        {
            // On a common trace with an acute tangent cone, all its nonzero secants have a
            // nonzero tangent component. An orthogonal translation leaves that component unchanged.
            var points = trace.ControlPoints;
            var tangents = new Vector3d[points.Length - 1];
            for (var i = 0; i < tangents.Length; i++)
                points[i + 1].OffsetFrom(points[i]).TryNormalizeDirection(out tangents[i]);
            for (var i = 0; i < tangents.Length; i++)
                for (var j = i + 1; j < tangents.Length; j++)
                    if (tangents[i].Dot(tangents[j]) < 0)
                        return false;
            return true;
        }
    }
}
