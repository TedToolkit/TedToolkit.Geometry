// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace TedToolkit.Geometry;

internal static class DegenerateSheetRoundGeometry
{
    internal const double EndStation = 1.05;
    internal const double Radius = .5;

    internal readonly record struct Section(double Station, double Q, double InverseLength, double Lateral)
    {
        public double Weight => Math.Sqrt((1 - Lateral) * (1 + Lateral));
        public Point3d RightContact => new((1 - Q) * 5, 5 * (Station - 1), 5 * Station * Station * Q * Q);
        public Point3d LeftContact => Mirror(RightContact);
        public Point3d Centre => new(0, RightContact.Y + 2 * Radius * Station * Q * Q * InverseLength,
            RightContact.Z - Radius * InverseLength);

        public Point3d At(double alpha)
        {
            if (alpha == 1)
                return RightContact;
            if (alpha == -1)
                return LeftContact;
            var x = alpha * Radius * Lateral;
            var gain = Radius * InverseLength * (Math.Sqrt(1 - alpha * alpha * Lateral * Lateral) / Weight - 1);
            return new(x, RightContact.Y - 2 * Station * Q * Q * gain, RightContact.Z + gain);
        }

        public Point3d MiddleControl
        {
            get
            {
                var gain = Radius * InverseLength * (1 / (Weight * Weight) - 1);
                return new(0, RightContact.Y - 2 * Station * Q * Q * gain, RightContact.Z + gain);
            }
        }

        public double RoundV(double alpha) => alpha switch
        {
            // The symmetric circle chart puts both exact contacts on its natural boundary.
            1 => 0,
            -1 => 1,
            _ => .5 * (1 - (1 + Weight) * alpha / (1 + Math.Sqrt(1 - alpha * alpha * Lateral * Lateral))),
        };
    }

    internal readonly record struct CapStation(Point3d Point, Point3d RoundUv, Point3d RightUv, Point3d LeftUv);

    internal static Section At(double station)
    {
        if (station == 0)
            return new(0, 1, 1, 0);
        var q = SolveContact(station);
        var inverse = 1 / Length(station, q);
        return new(station, q, inverse, 2 * station * station * q * inverse);
    }

    internal static CapStation ReadCap(double alpha)
    {
        var station = alpha == 1 ? 1 : Root(1, EndStation, v => CapResidual(At(v), alpha));
        var section = At(station);
        var point = alpha == 1 ? section.RightContact : section.At(alpha);
        return new(point, new(station, section.RoundV(alpha), 0), new(point.X / 5, point.Y / 5, 0),
            new(1 - point.X / 5, point.Y / 5, 0));
    }

    internal static bool ProveCap(out double dv, out double da, out double dy)
    {
        // The q-root decreases with v. Enclose it using both endpoint roots and certified signs.
        // Implicit differentiation then bounds the residual in the two independent chart coordinates.
        dv = double.PositiveInfinity;
        da = double.PositiveInfinity;
        dy = double.PositiveInfinity;
        const int cells = 24;
        for (var i = 0; i < cells; i++)
        {
            var lo = 1 + (EndStation - 1) * (i / (double)cells);
            var hi = 1 + (EndStation - 1) * ((i + 1d) / cells);
            var qLo = SolveContact(hi) - 2e-13;
            var qHi = SolveContact(lo) + 2e-13;
            if (!(Residual(new(hi, 0), new(qLo, 0)).Value.Low > 0 && Residual(new(lo, 0), new(qHi, 0)).Value.High < 0))
                return false;
            var station = new RoundedInterval(lo, hi);
            var q = new RoundedInterval(qLo, qHi);
            var residualV = Residual(new(station, 1), new(q, 0)).Derivative;
            var residualQ = Residual(new(station, 0), new(q, 1)).Derivative;
            if (!(residualQ.High < 0))
                return false;
            var qSlope = (0d - residualV) / residualQ;
            for (var j = 0; j < cells; j++)
            {
                var alpha = new RoundedInterval(j / (double)cells, (j + 1d) / cells);
                var along = Apex(new(station, 1), new(q, qSlope), new(alpha, 0));
                var across = Apex(new(station, 0), new(q, 0), new(alpha, 1));
                dv = Math.Min(dv, along.Residual.Derivative.Low);
                da = Math.Min(da, across.Residual.Derivative.Low);
                dy = Math.Min(dy, along.Y.Derivative.Low);
            }
        }
        var endQ = SolveContact(EndStation);
        var end = Apex(new(EndStation, 0), new(new(endQ - 2e-13, endQ + 2e-13), 0), new(0, 0));
        return dv > 0 && da > 0 && dy > 0 && end.Residual.Value.Low > 0 && end.Y.Value.Low > 0;
    }

    internal static Point3d Mirror(Point3d point) => new(-point.X, point.Y, point.Z);

    private static double Length(double v, double q) => Math.Sqrt(1 + 4 * v * v * q * q * (v * v + q * q));

    private static double SolveContact(double station) => Root(.9, 1, q => station * station * q / Length(station, q) - 5 * (1 - q));

    private static double CapResidual(Section section, double alpha)
    {
        var point = section.At(alpha);
        var q = 1 - point.X / 5;
        var north = 1 - point.Y / 5;
        return point.Z - 5 * q * q * north * north;
    }

    private static double Root(double low, double high, Func<double, double> residual)
    {
        if (residual(low) > 4e-14 || residual(high) < -4e-14)
            throw new ArithmeticException("The constrained root is outside its bracket.");
        for (var i = 0; i < 48; i++)
        {
            var middle = low + (high - low) * .5;
            if (residual(middle) < 0)
                low = middle;
            else
                high = middle;
        }
        return (low + high) * .5;
    }

    private static Dual Residual(Dual v, Dual q) => 5 * (1 - q) - v * v * q / Length(v, q);
    private static Dual Length(Dual v, Dual q) => (1 + 4 * v * v * q * q * (v * v + q * q)).Sqrt();

    private static (Dual Residual, Dual Y) Apex(Dual v, Dual q, Dual alpha)
    {
        var w = Length(v, q);
        var a = 2 * v * v * q / w;
        var x = .5 * a * alpha;
        var gain = .5 / w * ((1 - alpha * alpha * a * a).Sqrt() / (1 - a * a).Sqrt() - 1);
        var y = 5 * (v - 1) - 2 * v * q * q * gain;
        var z = 5 * v * v * q * q + gain;
        var right = 1 - x / 5;
        var north = 1 - y / 5;
        return (z - 5 * right * right * north * north, y);
    }

    private readonly record struct Dual(RoundedInterval Value, RoundedInterval Derivative)
    {
        public static implicit operator Dual(double value) => new(value, 0);
        public static Dual operator +(Dual a, Dual b) => new(a.Value + b.Value, a.Derivative + b.Derivative);
        public static Dual operator -(Dual a, Dual b) => new(a.Value - b.Value, a.Derivative - b.Derivative);
        public static Dual operator *(Dual a, Dual b) => new(a.Value * b.Value, a.Derivative * b.Value + a.Value * b.Derivative);
        public static Dual operator /(Dual a, Dual b) => new(a.Value / b.Value,
            (a.Derivative * b.Value - a.Value * b.Derivative) / b.Value.Square());
        public Dual Sqrt()
        {
            if (!(Value.Low > 0))
                throw new ArithmeticException("A declared regular apex chart reaches its pole.");
            var root = RoundedInterval.Outward(Math.Sqrt(Value.Low), Math.Sqrt(Value.High));
            return new(root, Derivative / (2 * root));
        }
    }
}
