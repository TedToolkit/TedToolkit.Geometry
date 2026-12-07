// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_extrusion/p1.rs and topology/geometry_write.rs.

namespace TedToolkit.Geometry.Convert;

public static partial class LegacySurfaceWriter
{
    /// <summary>Writes an authored linear extrusion with its generator and exact spline chart.</summary>
    /// <param name="surface">The extrusion to encode.</param>
    /// <param name="domain">The finite rectangle in the authored profile and translation parameter order.</param>
    /// <param name="version">The database version of the enclosing format.</param>
    /// <param name="encoding">The requested text or binary encoding.</param>
    /// <param name="swapAxes">Whether the spline stores the generator along V and the translation along U.</param>
    /// <returns>The complete typed surface record.</returns>
    /// <remarks>Angular generators use degrees in the resulting STEP chart. A reversed ellipse arc keeps
    /// its traversal direction in the spline chart and writes ascending angular bounds in the STEP chart.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The domain or encoding is invalid.</exception>
    /// <exception cref="ArgumentException">The profile has an interior position break.</exception>
    /// <exception cref="NotSupportedException">The profile has no exact representation in the legacy layout.</exception>
    /// <exception cref="ArithmeticException">The control net or parameters exceed the finite range.</exception>
    public static byte[] Write(LinearExtrusionSurface3d surface, Bounds2d domain, ulong version,
        LegacyDatabaseEncoding encoding, bool swapAxes = false)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!Enum.IsDefined(encoding))
            throw new ArgumentOutOfRangeException(nameof(encoding));
        var form = surface.BuildMappedSplineForm(domain, swapAxes, out var splineGenerator, out var arc);
        var generator = MakeExtrusionGenerator(surface.Profile, domain.U, splineGenerator, arc);
        var stepDomain = generator is LegacyConicCurve { PolarConversion: not null } conic
            ? new Bounds2d(conic.StepDomain, domain.V)
            : domain;
        var classification = surface.ClassifyProfile(domain.U);
        var orientation = classification.Orientation switch
        {
            LinearExtrusionProfileOrientation.Linear => ExtrusionGeneratorOrientation.Linear,
            LinearExtrusionProfileOrientation.Nonplanar => ExtrusionGeneratorOrientation.Nonplanar,
            LinearExtrusionProfileOrientation.Perpendicular => ExtrusionGeneratorOrientation.Perpendicular,
            LinearExtrusionProfileOrientation.Coplanar => ExtrusionGeneratorOrientation.Coplanar,
            LinearExtrusionProfileOrientation.Independent => ExtrusionGeneratorOrientation.Oblique,
            _ => ExtrusionGeneratorOrientation.Undefined,
        };
        var origin = splineGenerator.Evaluate(splineGenerator.DomainStart);
        var undefined = LegacyGeometryFormat.Undefined;
        var archived = new LegacyExtrusionSurface(origin, surface.TranslationPerUnit, stepDomain, generator,
            swapAxes, orientation, classification.ReferencePoint ?? new(undefined, undefined, undefined),
            classification.ReferenceDirection ?? new(undefined, undefined, undefined),
            form.Spline, form.SplineDomain, splineForm: 8, splineKnotType: 1);
        return Write(archived, version, encoding);
    }

    private static ICurve3d MakeExtrusionGenerator(ICurve3d profile, ParameterInterval interval, BSplineCurve spline,
        EllipticalArc3d? arc)
    {
        if (arc is { } angular)
        {
            var start = profile is EllipticalArc3d source ?
                Math.FusedMultiplyAdd(interval.Min, source.SweepRadians, source.StartAngleRadians) : interval.Min;
            var degrees = new ParameterInterval(start * DegreesPerRadian, (start + angular.SweepRadians) * DegreesPerRadian);
            if (!(degrees.Length > 0 && double.IsFinite(degrees.Length)))
                throw new ArithmeticException("The extrusion's angular interval cannot be represented in degrees.");
            var ellipse = angular.Ellipse;
            var kind = profile is Circle3d or CircularArc3d ? LegacyConicKind.Circle : LegacyConicKind.Ellipse;
            var reversed = angular.SweepRadians < 0;
            var polar = LegacyPolarConversion.Build(spline, ellipse.Frame, degrees, ellipse.XRadius, ellipse.YRadius, reversed);
            return new LegacyConicCurve(kind, 3, ellipse.Frame, degrees, ellipse.XRadius, ellipse.YRadius, reversed, spline, polar);
        }
        return profile switch
        {
            Line3d line => MakeLine(line.Origin, line.Direction, interval, spline),
            LineSegment3d segment => MakeLine(segment.Start, segment.End.OffsetFrom(segment.Start), interval, spline),
            Parabola3d parabola => new LegacyConicCurve(LegacyConicKind.Parabola, 3, parabola.Frame, interval,
                parabola.FocalDistance, 0, reversed: false, spline, polar: null),
            Hyperbola3d hyperbola => new LegacyConicCurve(LegacyConicKind.Hyperbola, 3, hyperbola.Frame, interval,
                hyperbola.SemiAxis, hyperbola.SemiImaginaryAxis, reversed: false, spline, polar: null),
            _ => spline,
        };
    }

    private static LegacyGeneratorLine MakeLine(Point3d origin, Vector3d velocity, ParameterInterval interval, BSplineCurve spline)
    {
        if (!velocity.TryGetLengthAndDirection(out var speed, out var direction) || !double.IsFinite(speed))
            throw new NotSupportedException("The extrusion's generating line has no finite nonzero direction.");
        return new(origin, direction, speed, interval, spline, reversed: false, dimension: 3);
    }
}
