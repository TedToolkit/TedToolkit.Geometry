// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ring-torus meridian selection in solidcore/src/offset/shell_seams.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool TryReadTorusShellSweep(BrepFace face, Frame3d frame, out bool alongU)
    {
        alongU = false;
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var mid = ReadShellMeridian(frame, surface.Evaluate(domain.U.Midpoint, domain.V.Midpoint));
        var u = ReadShellMeridian(frame, surface.Evaluate(domain.U.Evaluate(.25), domain.V.Midpoint));
        var v = ReadShellMeridian(frame, surface.Evaluate(domain.U.Midpoint, domain.V.Evaluate(.25)));
        if (mid is not { } origin || u is not { } atU || v is not { } atV)
            return false;
        alongU = ShellMeridianDistance(origin, atU) > 1e-4;
        return alongU != (ShellMeridianDistance(origin, atV) > 1e-4);
    }

    private bool IsTorusShellMeridian(BrepFace face, BrepEdgeId edge, bool alongU)
    {
        var domain = alongU ? face.Surface.ActiveSurfaceBounds.U : face.Surface.ActiveSurfaceBounds.V;
        var resolution = 1e-9 * domain.Length;
        var minimum = false;
        var maximum = false;
        foreach (var use in GetRadialEdgeUses(edge))
        {
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (BrepCurveGeometry.ReadExactAffineSpline(trim, new(trim.DomainStart, trim.DomainEnd)) is not { } spline)
                return false;
            var first = alongU ? spline.ControlPoints[0].X : spline.ControlPoints[0].Y;
            foreach (var control in spline.ControlPoints)
                if (!(Math.Abs((alongU ? control.X : control.Y) - first) <= resolution))
                    return false;
            minimum |= Math.Abs(first - domain.Min) <= resolution;
            maximum |= Math.Abs(first - domain.Max) <= resolution;
        }
        return minimum && maximum;
    }

    private static bool TryReadTorusShellSeamDirection(BrepFace face, TorusFaceLabel torus, out Vector3d direction)
    {
        direction = default;
        if (!(torus.MajorRadius > torus.MinorRadius && torus.MinorRadius > 0) ||
            !TryReadTorusShellSweep(face, torus.Frame, out var alongU))
            return false;
        var domain = face.Surface.ActiveSurfaceBounds;
        var start = alongU ? face.Surface.Evaluate(domain.U.Min, domain.V.Midpoint)
            : face.Surface.Evaluate(domain.U.Midpoint, domain.V.Min);
        if (ReadShellMeridian(torus.Frame, start) is not { } angle)
            return false;
        direction = ShellRadialDirection(torus.Frame, angle);
        return true;
    }

    private ShellSeamPlacement ChooseTorusShellMeridian(BrepFaceId face, TorusFaceLabel torus, bool reversed,
        ParameterInterval gap, double current, double shellDistance, CancellationToken cancellationToken)
    {
        ReadOnlySpan<double> fractions = [.5, .25, .75];
        foreach (var fraction in fractions)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var candidate = gap.Evaluate(fraction);
            var turn = WrapShellMeridian(candidate - current);
            if (Math.Min(turn, Math.Tau - turn) <= .001 * Math.Tau)
            {
                if (fraction == .5)
                    return new(ShellSeamPlacementStatus.AlreadyClear, FreeAngularWindow: gap);
                continue;
            }
            if (IsTorusShellChartInUse(face, torus, ShellRadialDirection(torus.Frame, turn), reversed, shellDistance,
                    cancellationToken))
                continue;
            return new(ShellSeamPlacementStatus.Turn, ShellRadialDirection(torus.Frame, candidate), gap);
        }
        return new(ShellSeamPlacementStatus.NoGap);
    }

    private bool IsTorusShellChartInUse(BrepFaceId face, TorusFaceLabel torus, Vector3d rotatedX, bool reversed,
        double shellDistance, CancellationToken cancellationToken)
    {
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == face.Index || _faces[i].FirstSideIsReversed != reversed || _faces[i].SurfaceLabel is not TorusFaceLabel other)
                continue;
            // A torus offset can keep this chart while changing only the minor radius.
            var radiusDifference = Math.Abs(torus.MinorRadius - other.MinorRadius);
            var sameRadius = radiusDifference <= Tolerance;
            var matchingOffset = shellDistance != 0 && Math.Max(torus.MinorRadius, other.MinorRadius) >= Tolerance &&
                Math.Abs(radiusDifference - Math.Abs(shellDistance)) <= Tolerance;
            if ((sameRadius || matchingOffset) && Math.Abs(torus.MajorRadius - other.MajorRadius) <= Tolerance &&
                torus.Frame.Origin.OffsetFrom(other.Frame.Origin).Length <= Tolerance &&
                torus.Frame.ZAxis.Subtract(other.Frame.ZAxis).Length <= 1e-9 &&
                rotatedX.Subtract(other.Frame.XAxis).Length <= 1e-9 &&
                ShellMeridianDistance(torus.TubeStartRadians, other.TubeStartRadians) <= 1e-9)
                return true;
        }
        return false;
    }

    private static double ShellMeridianDistance(double first, double second)
    {
        var off = WrapShellMeridian(first - second);
        return Math.Min(off, Math.Tau - off);
    }
}
