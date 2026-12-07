// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the archived conics and polar conversion readers in curve/ellipse/p1.rs, parabola.rs, and hyperbola.rs.

using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

public static partial class LegacyCurveReader
{
    private static LegacyConicCurve ReadConic(ref LegacyDatabaseReader reader, long type, int dimension, ulong version)
    {
        var origin = reader.ReadVector().AsPoint();
        var x = reader.ReadVector();
        var y = reader.ReadVector();
        if (!Frame3d.TryCreate(origin, x, y, out var frame))
            throw reader.Invalid("The conic placement does not have finite directions.");
        var angles = reader.ReadInterval();
        var firstLength = reader.ReadDouble();
        reader.SkipLine();
        var secondLength = 0.0;
        if (type != ParabolaType)
        {
            secondLength = reader.ReadDouble();
            reader.SkipLine();
        }
        var angular = type is CircleType or EllipseType;
        var reversed = false;
        LegacyPolarConversion? polar = null;
        if (angular)
        {
            reversed = reader.ReadFlag();
            reader.SkipLine();
            reader.SkipLine(); // ASCII label before the polar table.
            (polar, _) = ReadPolarConversion(ref reader, version, depth: 0, allowOwnedCurve: false);
        }
        var spline = ReadSpline(ref reader, dimension, version, out var storedDimension);
        if (angular && dimension == 2 && storedDimension == 3)
        {
            (frame, firstLength, secondLength) = ProjectEllipse(frame, firstLength, secondLength);
            angles = ProjectedAngles(frame, firstLength, secondLength, angles, spline, reversed);
            polar = LegacyPolarConversion.Build(spline, frame, angles, firstLength, secondLength, reversed);
        }
        var kind = type switch
        {
            CircleType => LegacyConicKind.Circle,
            EllipseType => LegacyConicKind.Ellipse,
            ParabolaType => LegacyConicKind.Parabola,
            _ => LegacyConicKind.Hyperbola,
        };
        return new(kind, dimension, frame, angles, firstLength, secondLength, reversed, spline, polar);
    }

    internal static (LegacyPolarConversion Table, LegacyConicCurve? Curve) ReadPolarConversion(ref LegacyDatabaseReader reader,
        ulong version, int depth, bool allowOwnedCurve)
    {
        var initialized = reader.ReadFlag();
        reader.SkipLine();
        var knotCount = reader.ReadUInt64();
        reader.SkipLine();
        var angleCount = reader.ReadUInt64();
        reader.SkipLine();
        var exactCount = reader.ReadUInt64();
        reader.SkipLine();
        var hasOwnedCurve = reader.ReadFlag();
        reader.SkipLine();
        if (hasOwnedCurve && !allowOwnedCurve)
            throw reader.Invalid("An ellipse's archived polar table cannot own another curve.");
        if (knotCount > (ulong)Array.MaxLength || angleCount > (ulong)Array.MaxLength || exactCount > (ulong)Array.MaxLength)
            throw reader.Invalid("A polar table count exceeds the supported array size.");
        if (reader.IsAscii)
            reader.EnsureAvailable(knotCount + angleCount + exactCount, 1);
        else
            reader.EnsureAvailable(8 * (knotCount + angleCount) + 4 * exactCount, 1);
        var knots = ReadReals(ref reader, (int)knotCount);
        var angles = ReadReals(ref reader, (int)angleCount);
        var exact = new bool[(int)exactCount];
        for (var i = 0; i < exact.Length; i++)
        {
            exact[i] = reader.ReadFlag();
            if (i > 0 && i % 5 == 0)
                reader.SkipLine();
        }
        if (exact.Length % 5 != 0)
            reader.SkipLine();
        reader.SkipLine(); // ASCII label for the owned curve or the back pointer.
        var table = new LegacyPolarConversion(initialized, knots, angles, exact);
        if (!hasOwnedCurve)
            return (table, null);
        var curve = ReadCurve(ref reader, version, depth + 1) as LegacyConicCurve;
        return curve is { Kind: LegacyConicKind.Circle or LegacyConicKind.Ellipse }
            ? (table, curve) : throw reader.Invalid("The archived sweep converter must own an angular conic.");

        static double[] ReadReals(ref LegacyDatabaseReader reader, int count)
        {
            var values = new double[count];
            for (var i = 0; i < values.Length; i++)
            {
                values[i] = reader.ReadDouble();
                if (i > 0 && i % 5 == 0)
                    reader.SkipLine();
            }
            if (count % 5 != 0)
                reader.SkipLine();
            return values;
        }
    }

    private static (Frame3d Frame, double XLength, double YLength) ProjectEllipse(Frame3d frame, double radiusX, double radiusY)
    {
        var center = new Point3d(frame.Origin.X, frame.Origin.Y, 0);
        var x = new Vector3d(frame.XAxis.X, frame.XAxis.Y, 0);
        var y = new Vector3d(frame.YAxis.X, frame.YAxis.Y, 0);
        if (Math.Abs(x.Dot(y)) < 1e-12)
        {
            x = x.Scale(radiusX);
            y = y.Scale(radiusY);
        }
        else
        {
            var a = x.Scale(radiusX);
            var b = y.Scale(radiusY);
            var scale = Math.Max(a.MaximumMagnitude, b.MaximumMagnitude);
            var sa = a.Divide(scale);
            var sb = b.Divide(scale);
            var mixed = sa.Dot(sb);
            var roots = PolynomialRoots.SolveQuadratic(mixed, sb.Dot(sb) - sa.Dot(sa), -mixed, 1e-12);
            if (roots.Count == 0)
                throw new ArithmeticException("The projected ellipse's axis equation has no real root.");
            var first = Math.Atan(roots.First);
            var second = roots.Count == 2 ? Math.Atan(roots.Second) : first + Math.PI / 2;
            if (second < first)
                second += Math.PI;
            x = a.Scale(Math.Cos(first)).Add(b.Scale(Math.Sin(first)));
            y = a.Scale(Math.Cos(second)).Add(b.Scale(Math.Sin(second)));
        }
        var lengthX = x.Length;
        var lengthY = y.Length;
        if (!(lengthX > 1e-12 && lengthY > 1e-12) || !Frame3d.TryCreate(center, x, y, out var result))
            throw new ArgumentException("A projected conic must have two independent finite axes.");
        return (result, lengthX, lengthY);
    }

    private static ParameterInterval ProjectedAngles(Frame3d frame, double rx, double ry, ParameterInterval previous,
        ICurve3d spline, bool reversed)
    {
        var low = LegacyPolarConversion.ReadAngle(frame, rx, ry, spline.Evaluate(reversed ? spline.DomainEnd : spline.DomainStart));
        if (previous.Length >= 360 - 1e-12)
        {
            if (low > 1e-10 && low < 360 - 1e-10)
                return new(low - 360, low);
            return previous.Min < -180 ? new(-360, 0) : new(0, 360);
        }
        var high = LegacyPolarConversion.ReadAngle(frame, rx, ry, spline.Evaluate(reversed ? spline.DomainStart : spline.DomainEnd));
        if (high < low)
            high += 360;
        var shift = 360 * Math.Round((previous.Midpoint - (low + high) / 2) / 360);
        low += shift;
        high += shift;
        return new(Math.Abs(low - previous.Min) < 1e-9 ? previous.Min : low,
            Math.Abs(high - previous.Max) < 1e-9 ? previous.Max : high);
    }
}
