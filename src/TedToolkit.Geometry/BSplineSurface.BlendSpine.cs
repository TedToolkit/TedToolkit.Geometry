// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cubic strip join in surface/extend/blend.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal CertifiedSurfaceExtension SolveBlendSpineDistance(double distance, SurfaceBoundarySides side, Bounds2d measure,
        bool low, Func<double, (BSplineSurface? Surface, double Rounding)> make)
    {
        var boundary = low ? DomainU.Start : DomainU.End;
        var other = low ? DomainU.End : DomainU.Start;
        var inside = low ? _knotsU[4] : _knotsU[^5];
        var span = Math.Abs(inside - boundary);
        if (!(span > 0 && double.IsFinite(span)) || boundary != (low ? _knotsU[0] : _knotsU[^1]) ||
            !KeepsDistinctKnots(_knotsU, RequiredKnotGap(other, boundary)))
            throw new ArgumentException("The continuation requires a clamped, resolvable spine boundary.", nameof(side));
        var sign = low ? -1 : 1;
        var least = FindMinimumKnotStep(boundary, other, span, sign);
        var speed = EvaluateWithDerivatives(boundary, measure.Midpoint.Y).DerivativeU.Length;
        return SolveCertifiedExtension(distance, side, measure, least, speed, span, step =>
        {
            var target = boundary + sign * step;
            if (!double.IsFinite(target) || Math.Abs(target - boundary) < RequiredKnotGap(other, target))
                return default;
            var result = make(target);
            return (result.Surface, result.Rounding, false, 0);
        });
    }

    internal (BSplineSurface Surface, double JoinError, double Rounding)? AppendBlendSpineStrip(BSplineSurface strip, bool low)
    {
        const int degree = 3;
        var width = ControlPointCountV;
        if (strip.DegreeU != degree || strip.DegreeV != DegreeV || !strip.KnotsV.SequenceEqual(KnotsV) ||
            (low ? strip.DomainU.End != DomainU.Start : strip.DomainU.Start != DomainU.End))
            return null;
        var head = low ? strip : this;
        var tail = low ? this : strip;
        // A shared boundary becomes an interior knot with multiplicity three.
        var knots = new double[head._knotsU.Length + tail._knotsU.Length - degree - 2];
        head.KnotsU[..^(low ? degree + 1 : 1)].CopyTo(knots);
        tail.KnotsU[(low ? 1 : degree + 1)..].CopyTo(knots.AsSpan(head._knotsU.Length - (low ? degree + 1 : 1)));
        if (!KeepsDistinctKnots(knots, RequiredKnotGap(knots[0], knots[^1])))
            return null;

        var rational = _weights.Length != 0 || strip._weights.Length != 0;
        var added = (strip.ControlPointCountU - 1) * width;
        var points = new Point3d[SurfaceExtensionGridSize(width, ControlPointCountU + strip.ControlPointCountU - 1)];
        var weights = rational ? new double[points.Length] : [];
        var from = low ? 0 : width;
        var to = low ? 0 : _controlPoints.Length;
        var original = low ? added : 0;
        ControlPoints.CopyTo(points.AsSpan(original));
        strip.ControlPoints.Slice(from, added).CopyTo(points.AsSpan(to));
        if (rational)
        {
            weights.AsSpan(original, _controlPoints.Length).Fill(1);
            Weights.CopyTo(weights.AsSpan(original));
        }

        var referenceJoint = low ? added : 0;
        var storedJoint = low ? added : _controlPoints.Length - width;
        Interval scale = ((Interval)ReadWeight(this, low ? 0 : _controlPoints.Length - width))
            .TightDivide(ReadWeight(strip, referenceJoint));
        var origin = strip._controlPoints[referenceJoint];
        var reach = 0d;
        var floor = double.PositiveInfinity;
        var jointPosition = 0d;
        var jointWeight = 0d;
        var weightRounding = 0d;
        for (var i = 0; i < strip._controlPoints.Length; i++)
        {
            var joint = referenceJoint <= i && i < referenceJoint + width;
            var index = joint ? storedJoint + i - referenceJoint : to + i - from;
            var ideal = scale.TightMultiply(ReadWeight(strip, i));
            var weight = joint ? ReadWeight(this, index - original) : Midpoint(ideal);
            if (!(ideal.Low > 0 && weight > 0 && double.IsFinite(weight)))
                return null;
            if (!joint && rational)
                weights[index] = weight;
            var error = ((Interval)weight).TightSubtract(ideal).Magnitude;
            floor = Math.Min(floor, weight);
            reach = Math.Max(reach, ReadNorm(Difference(strip._controlPoints[i], origin)).High);
            if (joint)
            {
                jointPosition = Math.Max(jointPosition, ReadNorm(Difference(points[index], strip._controlPoints[i])).High);
                jointWeight = Math.Max(jointWeight, error);
            }
            else
                weightRounding = Math.Max(weightRounding, error);
        }
        var factor = ((Interval)reach).TightMultiply(2).TightDivide(floor);
        var rounding = factor.TightMultiply(weightRounding).High;
        var joinError = ((Interval)jointPosition).TightAdd(factor.TightMultiply(jointWeight)).High;
        if (!double.IsFinite(rounding) || !double.IsFinite(joinError))
            return null;
        return (CreateUnclamped(degree, DegreeV, points, knots, _knotsV, weights), joinError, rounding);

        static double ReadWeight(BSplineSurface surface, int index) => surface._weights.Length == 0 ? 1 : surface._weights[index];
    }
}
