// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the homogeneous derivative bounds in SolidCraft's crates/sketch/src/freeform_offset.rs.

namespace TedToolkit.Geometry.Sketch;

/// <summary>Bounds a homogeneous Bézier restriction using its original parameter.</summary>
internal sealed class SketchOffsetBezier
{
    private readonly Control[] _net;

    private SketchOffsetBezier(Control[] net) => _net = net;

    public static SketchOffsetBezier FromExactSpan(BSplineCurve span, Point2d origin)
    {
        var net = new Control[span.ControlPoints.Length];
        var weights = span.Weights;
        var max = 1d;
        foreach (var weight in weights)
            max = Math.Max(weight, max);
        var denominator = SketchOffsetInterval.At(max);
        var local = SketchOffsetVectorBounds.At(origin.X, origin.Y);
        for (var index = 0; index < net.Length; index++)
        {
            var point = span.ControlPoints[index];
            var weight = weights.IsEmpty ? SketchOffsetInterval.At(1) :
                SketchOffsetInterval.At(weights[index]).DividePositive(denominator);
            if (!(weight.Lower > 0 && weight.IsFinite) || point.Z != 0)
                throw new ArithmeticException("The offset needs finite planar Bézier controls and positive weights.");
            net[index] = new((SketchOffsetVectorBounds.At(point.X, point.Y) - local) * weight, weight);
        }
        return new(net);
    }

    public static SketchOffsetBezier FromFit(PlanarFitSpan piece, Point2d origin)
    {
        var local = SketchOffsetVectorBounds.At(origin.X, origin.Y);
        return new([ControlAt(piece.Start), ControlAt(piece.FirstControl), ControlAt(piece.SecondControl), ControlAt(piece.End)]);

        Control ControlAt(Point2d point) => new(SketchOffsetVectorBounds.At(point.X, point.Y) - local, SketchOffsetInterval.At(1));
    }

    public SketchOffsetVectorBounds FitControl(int index) => _net[index].Numerator;

    internal int ControlCount => _net.Length;

    internal SketchOffsetVectorBounds CartesianControl(int index) => _net[index].Numerator.DividePositive(_net[index].Weight);

    public (SketchOffsetBezier Left, SketchOffsetBezier Right) Split(double parameter)
    {
        var work = (Control[])_net.Clone();
        var left = new Control[work.Length];
        var right = new Control[work.Length];
        left[0] = work[0];
        right[^1] = work[^1];
        var t = SketchOffsetInterval.At(parameter);
        var u = SketchOffsetInterval.At(1) - t;
        for (var count = work.Length - 1; count > 0; count--)
        {
            for (var index = 0; index < count; index++)
                work[index] = work[index].Mix(work[index + 1], u, t);
            left[work.Length - count] = work[0];
            right[count - 1] = work[count - 1];
        }
        return (new(left), new(right));
    }

    public SketchOffsetVectorBounds Site(bool atEnd)
    {
        var site = atEnd ? _net[^1] : _net[0];
        return site.Numerator.DividePositive(site.Weight);
    }

    public SketchOffsetVectorBounds NormalSite(bool atEnd, double distance)
    {
        var from = atEnd ? _net[^2] : _net[0];
        var to = atEnd ? _net[^1] : _net[1];
        var site = atEnd ? to : from;
        var position = site.Numerator.DividePositive(site.Weight);
        // Dividing by the endpoint weight and multiplying by the degree have
        // positive factors. The direction follows from the remaining numerator.
        var tangent = (to.Numerator - from.Numerator) - position * (to.Weight - from.Weight);
        return position + tangent.Left.DividePositive(tangent.Length) * SketchOffsetInterval.At(distance);
    }

    public double OffsetSecondDerivative(double distance)
    {
        var origin = Site(atEnd: false).Midpoint;
        var local = SketchOffsetVectorBounds.At(origin.X, origin.Y);
        var work = new Control[_net.Length];
        for (var index = 0; index < work.Length; index++)
            work[index] = new(_net[index].Numerator - local * _net[index].Weight, _net[index].Weight);

        Span<Control> hulls = stackalloc Control[4];
        var count = work.Length;
        for (var order = 0; order < hulls.Length; order++)
        {
            var hull = work[0];
            for (var index = 1; index < count; index++)
                hull = hull.Union(work[index]);
            hulls[order] = hull;
            var degree = SketchOffsetInterval.At(count - 1);
            if (count == 1)
            {
                work[0] = default;
                continue;
            }
            count--;
            for (var index = 0; index < count; index++)
                work[index] = work[index].Difference(work[index + 1], degree);
        }

        var w = hulls[0].Weight;
        var position = hulls[0].Numerator.DividePositive(w);
        var velocity = (hulls[1].Numerator - position * hulls[1].Weight).DividePositive(w);
        var acceleration = (hulls[2].Numerator - velocity * (hulls[1].Weight * SketchOffsetInterval.At(2)) -
            position * hulls[2].Weight).DividePositive(w);
        var jerk = (hulls[3].Numerator - acceleration * (hulls[1].Weight * SketchOffsetInterval.At(3)) -
            velocity * (hulls[2].Weight * SketchOffsetInterval.At(3)) - position * hulls[3].Weight).DividePositive(w);
        var speed = velocity.Length;
        if (speed.Lower <= 1e-12 || !speed.IsFinite)
            return double.PositiveInfinity;
        var curvature = velocity.Cross(acceleration).DividePositive(speed * speed * speed);
        if ((curvature * SketchOffsetInterval.At(distance)).Upper >= 1 - 1e-8)
            return double.PositiveInfinity;
        var accelerationBySpeed = SketchOffsetInterval.At(acceleration.Length.Upper).DividePositive(speed);
        var jerkBySpeed = SketchOffsetInterval.At(jerk.Length.Upper).DividePositive(speed);
        return (SketchOffsetInterval.At(acceleration.Length.Upper) + SketchOffsetInterval.At(Math.Abs(distance)) *
            (SketchOffsetInterval.At(2) * jerkBySpeed + SketchOffsetInterval.At(5) * accelerationBySpeed * accelerationBySpeed)).Upper;
    }

    public double CubicSecondDerivative()
    {
        var scale = SketchOffsetInterval.At(6);
        var two = SketchOffsetInterval.At(2);
        return Math.Max(((_net[2].Numerator - _net[1].Numerator * two + _net[0].Numerator) * scale).Length.Upper,
            ((_net[3].Numerator - _net[2].Numerator * two + _net[1].Numerator) * scale).Length.Upper);
    }

    public BSplineCurve ToCubic()
    {
        var controls = new Point3d[_net.Length];
        for (var index = 0; index < controls.Length; index++)
        {
            var midpoint = _net[index].Numerator.Midpoint;
            controls[index] = new(midpoint.X, midpoint.Y, 0);
        }
        return new(3, controls, [0, 0, 0, 0, 1, 1, 1, 1]);
    }

    private readonly record struct Control(SketchOffsetVectorBounds Numerator, SketchOffsetInterval Weight)
    {
        public Control Mix(Control next, SketchOffsetInterval u, SketchOffsetInterval t) =>
            new(Numerator * u + next.Numerator * t, Weight * u + next.Weight * t);
        public Control Difference(Control next, SketchOffsetInterval degree) => new((next.Numerator - Numerator) * degree,
            (next.Weight - Weight) * degree);
        public Control Union(Control other) => new(SketchOffsetVectorBounds.Union(Numerator, other.Numerator),
            SketchOffsetInterval.Union(Weight, other.Weight));
    }
}
