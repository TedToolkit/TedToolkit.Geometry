// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts STEP evaluation in SmCone, SmSphere, SmTorus, and SmSurfOfRevolution, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A cylinder, cone, sphere, torus, or spline profile revolved about a spatial axis.</summary>
/// <remarks>The STEP sweep coordinate is in degrees. The transverse coordinate is in the units of the generating profile.</remarks>
public sealed partial class SurfaceOfRevolution3d
{
    private const double RadiansPerDegree = Math.PI / 180;
    private const double EffectiveZero = 1e-12;
    private readonly BSplineCurve? _profile;
    private readonly LineSegment3d? _analyticLine;
    private readonly double _firstRadius;
    private readonly double _secondRadius;
    private readonly bool _circularProfile;
    private readonly bool _arcLengthSweep;
    private readonly bool _adjusted;
    private readonly ParameterInterval _linearReference;
    private readonly double _radiusSlope;
    private readonly bool _reverseSplineV;

    /// <summary>Creates a full revolution of a spline profile in world coordinates.</summary>
    /// <param name="frame">The frame whose origin and Z axis define the axis of revolution.</param>
    /// <param name="profile">The generating profile at zero degrees. Its active parameter interval becomes the STEP V interval.</param>
    /// <exception cref="ArgumentNullException">The profile is null.</exception>
    public SurfaceOfRevolution3d(Frame3d frame, BSplineCurve profile)
    {
        ArgumentNullException.ThrowIfNull(profile);
        Frame = frame;
        _profile = profile;
        StepDomain = new(new ParameterInterval(0, 360), new(profile.DomainStart, profile.DomainEnd));
    }

    /// <summary>Revolves a line segment while preserving its analytic supporting line for STEP inversion.</summary>
    /// <param name="frame">The frame whose origin and Z axis define the axis of revolution.</param>
    /// <param name="profile">The finite, nondegenerate segment at zero degrees. Its STEP V interval is [0, 1].</param>
    /// <exception cref="ArgumentException">The segment is nonfinite or has coincident endpoints.</exception>
    public static SurfaceOfRevolution3d CreateFromLineSegment(Frame3d frame, LineSegment3d profile)
    {
        if (!LineSegment3d.TryCreate(profile.Start, profile.End, out _))
            throw new ArgumentException("The generating line segment must be finite and nondegenerate.", nameof(profile));
        return new(frame, profile);
    }

    private SurfaceOfRevolution3d(Frame3d frame, LineSegment3d profile) : this(frame, profile.ToBSplineCurve())
    {
        _analyticLine = profile;
    }

    private SurfaceOfRevolution3d(Frame3d frame, ParameterInterval section, double firstRadius, double secondRadius,
        bool circularProfile = false, bool arcLengthSweep = false, double? radiusSlope = null, bool reverseSplineV = false)
    {
        Frame = frame;
        StepDomain = new(new ParameterInterval(0, 360), section);
        _firstRadius = firstRadius;
        _secondRadius = secondRadius;
        _circularProfile = circularProfile;
        _arcLengthSweep = arcLengthSweep;
        _linearReference = section;
        _radiusSlope = circularProfile ? 0 : radiusSlope ?? (secondRadius - firstRadius) / section.Length;
        _reverseSplineV = reverseSplineV;
    }

    private SurfaceOfRevolution3d(SurfaceOfRevolution3d source, Bounds2d domain)
    {
        Frame = source.Frame;
        StepDomain = domain;
        _profile = source._profile;
        _analyticLine = source._analyticLine;
        if (_analyticLine is { } line && _profile is { } spline &&
            (domain.V.Min < spline.DomainStart || domain.V.Max > spline.DomainEnd))
            _profile = line.ToBSplineCurve(new(Math.Min(0, domain.V.Min), Math.Max(1, domain.V.Max)));
        _firstRadius = source._firstRadius;
        _secondRadius = source._secondRadius;
        _circularProfile = source._circularProfile;
        _arcLengthSweep = source._arcLengthSweep;
        _linearReference = source._linearReference;
        _radiusSlope = source._radiusSlope;
        _reverseSplineV = source._reverseSplineV;
        _adjusted = true;
    }

    /// <summary>Gets the frame whose Z axis defines the axis of revolution.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the STEP parameter rectangle with unwrapped sweep angles in U.</summary>
    public Bounds2d StepDomain { get; }

    internal RollingBallSplineKind LinearSupportKind => _profile is not null || _circularProfile
        ? RollingBallSplineKind.Free
        : _radiusSlope == 0 ? RollingBallSplineKind.Cylinder : RollingBallSplineKind.Cone;

    /// <summary>Returns this surface on a new STEP parameter rectangle.</summary>
    /// <param name="domain">A sweep of at most 360 degrees and a positive-width interval on the generating profile.
    /// The bounds are ordered on each axis. Supply unwrapped angles, such as 300 to 430, to cross a seam.
    /// A spline profile stays within its active interval. A segment authored with <see cref="CreateFromLineSegment"/>
    /// continues along its supporting line.</param>
    /// <returns>The adjusted surface with the original laws for position and derivatives.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle has invalid widths, exceeds the profile limits,
    /// or extends a cone beyond its apex.</exception>
    public SurfaceOfRevolution3d WithStepDomain(Bounds2d domain)
    {
        var u = domain.U;
        var v = domain.V;
        ValidateSweep(u);
        if (_circularProfile && _firstRadius > 0)
            ValidateSweep(v);
        if (!(v.Length > 0 && double.IsFinite(v.Length)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (_profile is { } profile)
        {
            if (_analyticLine is null && (v.Min < profile.DomainStart || v.Max > profile.DomainEnd))
                throw new ArgumentOutOfRangeException(nameof(domain), "The rectangle exceeds the generating spline's interval.");
        }
        else if (_circularProfile)
        {
            if (_firstRadius == 0 && (v.Min < -90 || v.Max > 90))
                throw new ArgumentOutOfRangeException(nameof(domain), "Sphere latitudes run from -90 to 90 degrees.");
        }
        else if (!IsFiniteRadius(RadiusAt(v.Min)) || !IsFiniteRadius(RadiusAt(v.Max)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The rectangle exceeds the cone's valid height interval.");

        var adjusted = new Bounds2d(u, v);
        return adjusted == StepDomain ? this : new(this, adjusted);

        static bool IsFiniteRadius(double radius) => radius >= 0 && double.IsFinite(radius);

        static void ValidateSweep(ParameterInterval angles)
        {
            if (!(angles.Length <= 360 && angles.Length * RadiansPerDegree > 0))
                throw new ArgumentOutOfRangeException(nameof(domain), "Use a positive angular sweep no larger than one turn.");
        }
    }

    /// <summary>Creates a circular cylinder with its height measured along the frame's Z axis.</summary>
    /// <param name="frame">The axis frame. Its X axis defines the zero-degree direction.</param>
    /// <param name="radius">The finite positive radius.</param>
    /// <param name="heights">The axial interval, or null for the SMLib unbounded extent.</param>
    /// <exception cref="ArgumentOutOfRangeException">The radius or height interval is invalid.</exception>
    public static SurfaceOfRevolution3d CreateCylinder(Frame3d frame, double radius, ParameterInterval? heights = null)
    {
        RequireRadius(radius, nameof(radius));
        var interval = heights ?? ParameterInterval.Unbounded;
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(heights));
        return new(frame, interval, radius, radius, arcLengthSweep: true);
    }

    /// <summary>Creates a bounded cylindrical surface above its base center.</summary>
    /// <param name="frame">The base center and axis frame. Its X axis defines the zero-degree direction.</param>
    /// <param name="radius">The finite radius in model units, greater than 1e-12.</param>
    /// <param name="height">The finite distance along positive Z, greater than 1e-12.</param>
    /// <returns>The cylindrical surface on the axial interval from zero to the height.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The radius or height is nonfinite or at most 1e-12.</exception>
    public static SurfaceOfRevolution3d CreateBoundedCylinder(Frame3d frame, double radius, double height)
    {
        RequireBoundedDimension(radius, nameof(radius));
        RequireBoundedDimension(height, nameof(height));
        return CreateCylinder(frame, radius, new ParameterInterval(0, height));
    }

    /// <summary>Creates a bounded circular cone or frustum with the base in the frame's XY plane.</summary>
    /// <param name="frame">The axis frame. The top lies at positive Z.</param>
    /// <param name="baseRadius">The finite nonnegative base radius.</param>
    /// <param name="topRadius">The finite nonnegative top radius. Either end can be an apex.</param>
    /// <param name="height">The finite positive axial height.</param>
    /// <remarks>Equal radii use the cylinder's arc-length-scaled spline U domain.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A dimension is invalid or both end radii are zero.</exception>
    public static SurfaceOfRevolution3d CreateCone(Frame3d frame, double baseRadius, double topRadius, double height)
    {
        if (!(baseRadius >= 0 && double.IsFinite(baseRadius)))
            throw new ArgumentOutOfRangeException(nameof(baseRadius));
        if (!(topRadius >= 0 && double.IsFinite(topRadius)) || baseRadius == 0 && topRadius == 0)
            throw new ArgumentOutOfRangeException(nameof(topRadius));
        if (!(height > 0 && double.IsFinite(height) && double.IsFinite((topRadius - baseRadius) / height)))
            throw new ArgumentOutOfRangeException(nameof(height));
        return new(frame, new(0, height), baseRadius, topRadius, arcLengthSweep: baseRadius == topRadius);
    }

    /// <summary>Creates a circular cone extending from its apex toward positive Z, or a cylinder for zero semi-angle.</summary>
    /// <param name="frame">The axis frame. STEP height is measured from its origin.</param>
    /// <param name="baseRadius">The finite nonnegative radius at zero height.</param>
    /// <param name="semiAngleDegrees">The angle from the axis to the flank, from zero up to 90 degrees.</param>
    /// <param name="reverseSplineV">Whether the spline's V increases in the direction of decreasing STEP height.</param>
    /// <returns>The surface on the SMLib encoded height extent, with its apex included for a cone.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A dimension is invalid or the encoded cone cannot be represented.</exception>
    public static SurfaceOfRevolution3d CreateCone(Frame3d frame, double baseRadius, double semiAngleDegrees,
        bool reverseSplineV = false)
    {
        if (!(baseRadius >= 0 && double.IsFinite(baseRadius)))
            throw new ArgumentOutOfRangeException(nameof(baseRadius));
        if (!(semiAngleDegrees >= 0 && semiAngleDegrees < 90))
            throw new ArgumentOutOfRangeException(nameof(semiAngleDegrees));

        var slope = Math.Tan(semiAngleDegrees * RadiansPerDegree);
        var encoded = ParameterInterval.Unbounded;
        if (slope == 0)
        {
            RequireRadius(baseRadius, nameof(baseRadius));
            return new(frame, encoded, baseRadius, baseRadius, arcLengthSweep: true, reverseSplineV: reverseSplineV);
        }
        var apex = -baseRadius / slope;
        var farRadius = Math.FusedMultiplyAdd(slope, encoded.Max, baseRadius);
        if (!double.IsFinite(encoded.Max - apex) || !double.IsFinite(farRadius))
            throw new ArgumentOutOfRangeException(nameof(baseRadius), "The cone exceeds the finite coordinate range.");
        return new(frame, new(apex, encoded.Max), 0, farRadius, radiusSlope: slope, reverseSplineV: reverseSplineV);
    }

    /// <summary>Creates a sphere with longitude and latitude in degrees.</summary>
    /// <param name="frame">The frame whose origin is the sphere center and whose Z axis points to the north pole.</param>
    /// <param name="radius">The finite positive radius.</param>
    /// <exception cref="ArgumentOutOfRangeException">The radius is invalid.</exception>
    public static SurfaceOfRevolution3d CreateSphere(Frame3d frame, double radius)
    {
        RequireRadius(radius, nameof(radius));
        return new(frame, new(-90, 90), 0, radius, circularProfile: true);
    }

    /// <summary>Creates a torus with the sweep and meridian angles in degrees.</summary>
    /// <param name="frame">The frame in which the ring centers lie in the XY plane and the axis passes through the origin.</param>
    /// <param name="majorRadius">The distance from the axis to the generating circle's center in model units.</param>
    /// <param name="minorRadius">The radius of the generating circle in model units.</param>
    /// <returns>The toroidal support, including the horn or spindle form when the minor radius is at least the major radius.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A radius is nonfinite or at most 1e-12.</exception>
    public static SurfaceOfRevolution3d CreateTorus(Frame3d frame, double majorRadius, double minorRadius)
    {
        RequireBoundedDimension(majorRadius, nameof(majorRadius));
        RequireBoundedDimension(minorRadius, nameof(minorRadius));
        return new(frame, new(0, 360), majorRadius, minorRadius, circularProfile: true);
    }

    /// <summary>Evaluates a position using the STEP parameters.</summary>
    /// <param name="uDegrees">The sweep angle in degrees.</param>
    /// <param name="v">The axial height, meridian angle in degrees, or spline profile parameter.</param>
    /// <returns>The position in world coordinates.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is outside the STEP domain or nonfinite.</exception>
    /// <exception cref="ArithmeticException">The position exceeds double precision.</exception>
    public Point3d EvaluateStep(double uDegrees, double v) => EvaluateStepDerivatives(uDegrees, v, 0, []);

    /// <summary>Evaluates a position and mixed partials through the requested total order in STEP units.</summary>
    /// <param name="uDegrees">The sweep angle in degrees.</param>
    /// <param name="v">The axial height, meridian angle in degrees, or spline profile parameter.</param>
    /// <param name="maxTotalOrder">The highest sum of U and V differentiation orders, from zero through three.</param>
    /// <param name="derivatives">The packed partials in U-major order with V varying fastest, omitting the position.
    /// For order two, the sequence is V, VV, U, UV, UU.</param>
    /// <param name="sideV">The limit to use at an interior profile knot.</param>
    /// <returns>The position in world coordinates. Extra destination entries are left untouched.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside the STEP domain, or the order or side is invalid.</exception>
    /// <exception cref="ArgumentException">The destination cannot hold every requested partial.</exception>
    /// <exception cref="ArithmeticException">The position or a requested partial exceeds double precision.</exception>
    public Point3d EvaluateStepDerivatives(double uDegrees, double v, int maxTotalOrder, Span<Vector3d> derivatives,
        SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (maxTotalOrder is < 0 or > 3)
            throw new ArgumentOutOfRangeException(nameof(maxTotalOrder));
        ValidateStepParameters(uDegrees, v);
        if (sideV is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(sideV));
        if (derivatives.Length < (maxTotalOrder + 1) * (maxTotalOrder + 2) / 2 - 1)
            throw new ArgumentException("The destination does not hold every requested partial.", nameof(derivatives));

        Span<Vector3d> section = stackalloc Vector3d[maxTotalOrder + 1];
        var sectionDomain = StepDomain.V;
        if (v == sectionDomain.Min)
            sideV = SplineKnotSide.Right;
        else if (v == sectionDomain.Max)
            sideV = SplineKnotSide.Left;
        ReadSection(v, section, sideV);
        var (sin, cos) = SinCosDegrees(uDegrees);
        var position = Frame.ToWorld(Rotate(section[0], sin, cos).AsPoint());
        if (!position.IsFinite)
            throw new ArithmeticException("The STEP surface point exceeds the finite coordinate range.");

        var index = 0;
        var angularScale = 1d;
        for (var i = 0; i <= maxTotalOrder; i++)
        {
            for (var j = i == 0 ? 1 : 0; j <= maxTotalOrder - i; j++)
            {
                var direction = section[j];
                if (i != 0)
                    direction = i switch
                    {
                        1 => new(-direction.Y, direction.X, 0),
                        2 => new(-direction.X, -direction.Y, 0),
                        _ => new(direction.Y, -direction.X, 0),
                    };
                var partial = Frame.ToWorld(Rotate(direction.Scale(angularScale), sin, cos));
                if (!partial.IsFinite)
                    throw new ArithmeticException("The STEP surface partial exceeds the finite coordinate range.");
                derivatives[index++] = partial;
            }
            angularScale *= RadiansPerDegree;
        }
        return position;
    }

    private void ReadSection(double v, Span<Vector3d> section, SplineKnotSide side)
    {
        if (_profile is not null)
        {
            var point = _profile.EvaluateDerivatives(v, section[1..], side);
            section[0] = Frame.ToLocal(point).OffsetFrom(default);
            for (var i = 1; i < section.Length; i++)
                section[i] = Frame.ToLocal(section[i]);
            return;
        }

        if (_circularProfile)
        {
            var (sin, cos) = SinCosDegrees(v);
            var x = _secondRadius * cos;
            var z = _secondRadius * sin;
            section[0] = new(_firstRadius + x, 0, z);
            var scale = RadiansPerDegree;
            for (var j = 1; j < section.Length; j++)
            {
                (x, z) = (-z, x);
                section[j] = new(x * scale, 0, z * scale);
                scale *= RadiansPerDegree;
            }
            return;
        }

        section[0] = new(RadiusAt(v), 0, v);
        if (section.Length > 1)
            section[1] = new(_radiusSlope, 0, 1);
        if (section.Length > 2)
            section[2..].Clear();
    }

    private double RadiusAt(double height) => _radiusSlope == 0 || height == _linearReference.Min ? _firstRadius :
        height == _linearReference.Max ? _secondRadius : Math.FusedMultiplyAdd(_radiusSlope, height - _linearReference.Min, _firstRadius);

    private static (double Sin, double Cos) SinCosDegrees(double angle) => double.SinCosPi(angle % 360 / 180);

    private static Vector3d Rotate(Vector3d value, double sin, double cos) =>
        new(value.X * cos - value.Y * sin, value.X * sin + value.Y * cos, value.Z);

    private void ValidateStepParameters(double uDegrees, double v)
    {
        if (!double.IsFinite(uDegrees) || !StepDomain.U.Contains(uDegrees))
            throw new ArgumentOutOfRangeException(nameof(uDegrees));
        if (!double.IsFinite(v) || !StepDomain.V.Contains(v))
            throw new ArgumentOutOfRangeException(nameof(v));
    }

    private static void RequireRadius(double radius, string name)
    {
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(name);
    }

    private static void RequireBoundedDimension(double value, string name)
    {
        if (!(value > EffectiveZero && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(name);
    }
}
