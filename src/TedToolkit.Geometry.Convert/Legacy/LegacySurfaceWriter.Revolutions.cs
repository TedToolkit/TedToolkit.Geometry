// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sweep isocurve selection in surface/surf_of_revolution/p1.rs.

namespace TedToolkit.Geometry.Convert;

public static partial class LegacySurfaceWriter
{
    private const double DegreesPerRadian = 180 / Math.PI;

    /// <summary>Writes an authored surface of revolution with its analytic definition and rational spline chart.</summary>
    /// <param name="surface">The revolution to encode, with its current STEP bounds.</param>
    /// <param name="version">The database version of the enclosing format.</param>
    /// <param name="encoding">The requested text or binary encoding.</param>
    /// <returns>The complete typed surface record.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    /// <exception cref="ArgumentException">The profile lies on the axis or has a full interior knot break.</exception>
    /// <exception cref="NotSupportedException">The profile or sweep cannot be represented in the legacy layout.</exception>
    /// <exception cref="ArithmeticException">The spline or analytic definition exceeds the finite coordinate range.</exception>
    public static byte[] Write(SurfaceOfRevolution3d surface, ulong version, LegacyDatabaseEncoding encoding)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!Enum.IsDefined(encoding))
            throw new ArgumentOutOfRangeException(nameof(encoding));
        return Write(CreateRevolution(surface), version, encoding);
    }

    private static LegacyRevolutionSurface CreateRevolution(SurfaceOfRevolution3d surface)
    {
        var domain = surface.SplineDomain;
        var stepDomain = surface.StepDomain;
        var frame = surface.Frame;
        var spline = surface.ToBSplineSurface();
        var profile = surface.GetSplineGenerator();
        var kind = LegacyRevolutionKind.Revolution;
        var radius = 0d;
        var radialParameter = 0d;
        var insideOut = false;
        ICurve3d generator = profile;
        if (surface.LinearProfile is { } line)
        {
            kind = line.Slope == 0 ? LegacyRevolutionKind.Cylinder : LegacyRevolutionKind.Cone;
            radius = line.RadiusAtZero;
            radialParameter = Math.Atan(line.Slope) * DegreesPerRadian;
            insideOut = line.Reversed;
            var velocity = frame.ZAxis.Add(frame.XAxis.Scale(line.Slope));
            if (!velocity.TryGetLengthAndDirection(out var scale, out var direction) || !double.IsFinite(scale))
                throw new ArithmeticException("The revolution's generating line is outside the finite coordinate range.");
            generator = new LegacyGeneratorLine(frame.Origin.Along(frame.XAxis, radius), direction, scale, stepDomain.V,
                profile, insideOut, dimension: 3);
        }
        else if (surface.CircularProfile is { } circle)
        {
            kind = circle.MajorRadius == 0 ? LegacyRevolutionKind.Sphere : LegacyRevolutionKind.Torus;
            radius = kind == LegacyRevolutionKind.Sphere ? circle.MinorRadius : circle.MajorRadius;
            radialParameter = kind == LegacyRevolutionKind.Sphere ? 0 : circle.MinorRadius;
            if (!Frame3d.TryCreate(frame.Origin.Along(frame.XAxis, circle.MajorRadius), frame.XAxis, frame.ZAxis, out var meridian))
                throw new ArithmeticException("The revolution's generating circle is outside the finite coordinate range.");
            generator = MakeCircle(meridian, stepDomain.V, circle.MinorRadius, profile);
        }

        var sweep = ReadSweep(frame, stepDomain.U, spline, profile, domain.V.Min) ??
                    ReadSweep(frame, stepDomain.U, spline, profile, domain.V.Evaluate(0.45));
        if (sweep is null && kind != LegacyRevolutionKind.Revolution)
            throw new NotSupportedException("The analytic surface has no usable circular sweep section.");
        var table = sweep?.PolarConversion ?? new LegacyPolarConversion(false, [], [], []);
        var planar = kind != LegacyRevolutionKind.Revolution || IsMeridian(profile, frame);
        return new(kind, frame, stepDomain, radius, radialParameter, insideOut, makesGeneratorSpline: false,
            planar, swapsSplineAxes: false, generator, table, sweep, spline, domain, splineForm: 4, splineKnotType: 1);
    }

    private static LegacyConicCurve? ReadSweep(Frame3d frame, ParameterInterval angles, BSplineSurface surface,
        BSplineCurve generator, double parameter)
    {
        var atZero = generator.Evaluate(parameter);
        var local = frame.ToLocal(atZero);
        var radial = frame.XAxis.Scale(local.X).Add(frame.YAxis.Scale(local.Y));
        if (!radial.TryGetLengthAndDirection(out var radius, out var xAxis) || !(radius > 1e-12))
            return null;
        var center = frame.Origin.Along(frame.ZAxis, local.Z);
        if (!Frame3d.TryCreate(center, xAxis, frame.ZAxis.Cross(xAxis), out var sweepFrame))
            return null;
        return MakeCircle(sweepFrame, angles, radius, surface.CreateIsoCurveAtV(parameter));
    }

    private static LegacyConicCurve MakeCircle(Frame3d frame, ParameterInterval angles, double radius, BSplineCurve spline) =>
        new(LegacyConicKind.Circle, 3, frame, angles, radius, radius, reversed: false, spline,
            LegacyPolarConversion.Build(spline, frame, angles, radius, radius, reversed: false));

    private static bool IsMeridian(BSplineCurve spline, Frame3d frame)
    {
        var atCenter = spline.Evaluate(spline.DomainStart + (spline.DomainEnd - spline.DomainStart) / 2);
        var tolerance = 1e-10 * (1 + atCenter.MaximumMagnitude);
        foreach (var point in spline.ControlPoints)
            if (Math.Abs(frame.ToLocal(point).Y) > tolerance)
                return false;
        return true;
    }
}
