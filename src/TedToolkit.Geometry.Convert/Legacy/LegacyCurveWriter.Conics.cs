// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the archived conic layouts in curve/ellipse/p1.rs, hyperbola.rs, and parabola.rs.

using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

public static partial class LegacyCurveWriter
{
    private static LegacyConicCurve CreateConic(ICurve3d curve)
    {
        return curve switch
        {
            Circle3d circle => Angular(LegacyConicKind.Circle, new(circle.Frame, circle.Radius, circle.Radius), 0, Math.Tau),
            Ellipse3d ellipse => Angular(LegacyConicKind.Ellipse, ellipse, 0, Math.Tau),
            CircularArc3d arc => Angular(LegacyConicKind.Circle, new(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius),
                arc.StartAngleRadians, arc.EndAngleRadians - arc.StartAngleRadians),
            EllipticalArc3d arc => Angular(LegacyConicKind.Ellipse, arc.Ellipse, arc.StartAngleRadians, arc.SweepRadians),
            Parabola3d parabola => new(LegacyConicKind.Parabola, 3, parabola.Frame, parabola.Domain,
                parabola.FocalDistance, 0, false, parabola.ToBSplineCurve(), null),
            Hyperbola3d hyperbola => new(LegacyConicKind.Hyperbola, 3, hyperbola.Frame, hyperbola.Domain,
                hyperbola.SemiAxis, hyperbola.SemiImaginaryAxis, false, hyperbola.ToBSplineCurve(), null),
            _ => throw new NotSupportedException("The curve does not supply an archived conic definition."),
        };

        static LegacyConicCurve Angular(LegacyConicKind kind, Ellipse3d ellipse, double start, double sweep)
        {
            const double degreesPerRadian = 180 / Math.PI;
            if (sweep == 0)
                throw new NotSupportedException("An authored angular conic requires a nonzero sweep.");
            var spline = new EllipticalArc3d(ellipse, start, sweep).ToBSplineCurve();
            var domain = new ParameterInterval(start * degreesPerRadian, (start + sweep) * degreesPerRadian);
            var reversed = sweep < 0;
            var polar = LegacyPolarConversion.Build(spline, ellipse.Frame, domain, ellipse.XRadius, ellipse.YRadius, reversed);
            return new(kind, 3, ellipse.Frame, domain, ellipse.XRadius, ellipse.YRadius, reversed, spline, polar);
        }
    }

    private static void WriteConic(LegacyDatabaseWriter writer, LegacyConicCurve curve, ulong version, bool nativeBooleanOrder = false)
    {
        var (type, form) = curve.Kind switch
        {
            LegacyConicKind.Circle => (CircleType, 1L),
            LegacyConicKind.Ellipse => (EllipseType, 2L),
            LegacyConicKind.Parabola => (ParabolaType, 3L),
            _ => (HyperbolaType, 4L),
        };
        writer.WriteCurveHeader(type, curve.Dimension);
        writer.Vector(curve.Frame.Origin.OffsetFrom(default));
        writer.Vector(curve.Frame.XAxis);
        writer.Vector(curve.Frame.YAxis);
        writer.Reals([curve.StepDomain.Min, curve.StepDomain.Max]);
        writer.Reals([curve.XLength]);
        if (curve.Kind != LegacyConicKind.Parabola)
            writer.Reals([curve.YLength]);
        if (curve.PolarConversion is { } polar)
        {
            writer.FlagField(curve.IsSplineReversed, nativeBooleanOrder);
            writer.Text(" SmEllipse->PolarConverter\n"u8);
            WritePolarConversion(writer, polar, version, depth: 0, ownedCurve: null, nativeBooleanOrder);
        }
        WriteStoredSpline(writer, curve.Spline, version, (short)curve.Dimension, form);
    }

    internal static void WritePolarConversion(LegacyDatabaseWriter writer, LegacyPolarConversion polar, ulong version,
        int depth, LegacyConicCurve? ownedCurve, bool nativeBooleanOrder = false)
    {
        writer.FlagField(polar.IsInitialized, nativeBooleanOrder);
        writer.LongField(polar.Knots.Length);
        writer.LongField(polar.AnglesDegrees.Length);
        writer.LongField(polar.ExactSpans.Length);
        writer.FlagField(ownedCurve is not null, nativeBooleanOrder);
        WriteReals(writer, polar.Knots);
        WriteReals(writer, polar.AnglesDegrees);
        var flags = polar.ExactSpans;
        for (var i = 0; i < flags.Length; i++)
        {
            writer.WriteFlag(flags[i]);
            EndItem(writer, i);
        }
        if (flags.Length % 5 != 0)
            writer.Text("\n"u8);
        if (ownedCurve is null)
            writer.Text("Has No Copy of SmPolarConversion->CurveBeingConverted\n"u8);
        else
        {
            writer.Text(" SmPolarConversion->CurveBeingConverted\n"u8);
            WriteCurve(writer, ownedCurve, version, depth + 1, nativeBooleanOrder);
        }

        static void WriteReals(LegacyDatabaseWriter writer, ReadOnlySpan<double> values)
        {
            for (var i = 0; i < values.Length; i++)
            {
                writer.WriteDouble(values[i]);
                EndItem(writer, i);
            }
            if (values.Length % 5 != 0)
                writer.Text("\n"u8);
        }

        static void EndItem(LegacyDatabaseWriter writer, int index)
        {
            writer.Text(" "u8);
            if (index > 0 && index % 5 == 0)
                writer.Text("\n"u8);
        }
    }
}
