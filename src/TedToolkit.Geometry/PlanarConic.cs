// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmApiConicInputsValid and the angular evaluation of SmEllipse, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal static class PlanarConic
{
    private const double CoordinateLimit = 1e18;
    private const double UndefinedCoordinate = 1.23456e-61;

    internal static bool IsSingleTurn(ParameterInterval interval)
    {
        var slack = 1e-12 * (1 + interval.MaximumMagnitude);
        return interval.Min <= interval.Max && double.IsFinite(interval.Length) && interval.Length <= Math.Tau + slack;
    }

    internal static double SweepForSpline(ParameterInterval interval)
    {
        if (!IsSingleTurn(interval))
            throw new ArgumentOutOfRangeException(nameof(interval), "A periodic conic interval may cover at most one turn.");
        return Math.Min(interval.Length, Math.Tau);
    }

    internal static bool TryCreateWorldXYFrame(Point3d center, double xRadius, double yRadius, out Frame3d frame)
    {
        frame = default;
        return IsDefined(center.X) && IsDefined(center.Y) && IsDefined(center.Z) &&
            HasValidExtents(center.X, xRadius) && HasValidExtents(center.Y, yRadius) &&
            Frame3d.TryCreate(center, new(1, 0, 0), new(0, 1, 0), out frame);
    }

    internal static CurveDerivatives3d EvaluateAngularJet(Frame3d frame, double xRadius, double yRadius, double parameter)
    {
        var (sin, cos) = SinCos(parameter);
        return EvaluateAngularJet(frame, xRadius, yRadius, sin, cos);
    }

    internal static CurveDerivatives3d EvaluateAngularJet(Frame3d frame, double xRadius, double yRadius, double sin, double cos)
    {
        var x = xRadius * cos;
        var y = yRadius * sin;
        var tangent = frame.XAxis.Scale(-xRadius * sin).Add(frame.YAxis.Scale(yRadius * cos));
        var acceleration = frame.XAxis.Scale(-x).Add(frame.YAxis.Scale(-y));
        return new(frame.EvaluatePlane(new(x, y)), tangent, acceleration, tangent.Scale(-1));
    }

    internal static (double Sin, double Cos) SinCos(double angle) => angle switch
    {
        0 or Math.Tau or (-Math.Tau) => (0, 1),
        (Math.PI / 2) or (-3 * Math.PI / 2) => (1, 0),
        Math.PI or (-Math.PI) => (0, -1),
        (-Math.PI / 2) or (3 * Math.PI / 2) => (-1, 0),
        _ => Math.SinCos(angle),
    };

    private static bool IsDefined(double coordinate) => Math.Abs(coordinate) <= CoordinateLimit && coordinate != UndefinedCoordinate;

    private static bool HasValidExtents(double coordinate, double radius)
    {
        if (!(radius > 1e-12 && radius <= CoordinateLimit))
            return false;
        var minimum = coordinate - radius;
        var maximum = coordinate + radius;
        return minimum >= -CoordinateLimit && maximum <= CoordinateLimit && minimum < coordinate && maximum > coordinate;
    }
}
