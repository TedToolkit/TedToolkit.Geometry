// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the partial sphere, cone, and torus routes through CreateRotationalSweep in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents a partial cone whose modeled side or axis is within the profile tolerance.</summary>
public sealed class ConeSideTooShortException : ArgumentOutOfRangeException
{
    internal ConeSideTooShortException(double length, double minimumLength)
        : base("height", "The modeled cone side or axis is within the profile tolerance.")
    {
        Length = length;
        MinimumLength = minimumLength;
    }

    /// <summary>Gets the measured length of the first refused segment, in model units.</summary>
    public double Length { get; }

    /// <summary>Gets the threshold that the modeled segment must exceed, in model units.</summary>
    public double MinimumLength { get; }
}

/// <summary>Represents a partial cone whose modeled radii are both within the profile tolerance.</summary>
public sealed class ConeHasNoRadiusException : ArgumentOutOfRangeException
{
    internal ConeHasNoRadiusException(double baseRadius, double topRadius, double minimumRadius)
        : base(nameof(topRadius), "Both cone radii are within the profile tolerance.")
    {
        BaseRadius = baseRadius;
        TopRadius = topRadius;
        MinimumRadius = minimumRadius;
    }

    /// <summary>Gets the modeled distance of the base rim from the axis, in model units.</summary>
    public double BaseRadius { get; }

    /// <summary>Gets the modeled distance of the top rim from the axis, in model units.</summary>
    public double TopRadius { get; }

    /// <summary>Gets the threshold that at least one modeled radius must exceed, in model units.</summary>
    public double MinimumRadius { get; }
}

public static partial class BrepPrimitives
{
    private const double FullSweepThreshold = 359.99999;

    /// <summary>Creates a spherical sector with planar radial faces for a partial turn.</summary>
    /// <param name="frame">The center, polar axis, and zero-longitude direction.</param>
    /// <param name="radius">The finite radius in model units, greater than 1e-12 for a partial turn. A full turn also accepts a negative radius.</param>
    /// <param name="startAngleDegrees">The start longitude from X toward Y in degrees.</param>
    /// <param name="endAngleDegrees">The end longitude above the start by a positive sweep of at most 360 degrees.</param>
    /// <returns>A closed sector or the full sphere.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius or angular interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateSphere(Frame3d frame, double radius, double startAngleDegrees, double endAngleDegrees)
    {
        var sweep = GetSweep(startAngleDegrees, endAngleDegrees);
        if (IsFullTurn(sweep))
            return CreateSphere(frame, radius);
        ValidateFrame(frame);
        RequireSolidDimension(radius, nameof(radius));
        if (sweep >= FullSweepThreshold)
            return CreateSphere(RotationFrame(frame, startAngleDegrees % 360), radius);
        var arc = new CircularArc3d(new(Frame3d.Identity, radius), -Math.PI / 2, Math.PI / 2).ToBSplineCurve();
        var controls = arc.ControlPoints.ToArray();
        controls[0] = new(0, -radius, 0);
        controls[^1] = new(0, radius, 0);
        var meridian = new BSplineCurve(arc.Degree, controls, arc.Knots, arc.Weights);
        return CreateCappedRevolution(frame, startAngleDegrees, sweep,
            [meridian, ProfileLine(controls[^1], controls[0])]);
    }

    /// <summary>Creates a circular conic sector with planar radial faces and caps at positive-radius ends.</summary>
    /// <param name="frame">The base center, axial Z direction, and zero-azimuth direction.</param>
    /// <param name="baseRadius">The finite nonnegative radius at the base.</param>
    /// <param name="topRadius">The finite nonnegative radius at the top.</param>
    /// <param name="height">The finite axial height in model units, greater than 1e-12.</param>
    /// <param name="startAngleDegrees">The azimuth from X toward Y in degrees.</param>
    /// <param name="endAngleDegrees">The azimuth above the start by a positive sweep of at most 360 degrees.</param>
    /// <returns>A closed sector or the full conic solid.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension or angular interval is invalid, or neither radius exceeds 1e-12.</exception>
    /// <exception cref="ConeSideTooShortException">A partial turn has a usable modeled radius, but its side or axis is within the scaled profile tolerance.</exception>
    /// <exception cref="ConeHasNoRadiusException">Both modeled radii are within the scaled tolerance for a partial turn with a usable side and axis.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateCone(Frame3d frame, double baseRadius, double topRadius, double height,
        double startAngleDegrees, double endAngleDegrees)
    {
        var sweep = GetSweep(startAngleDegrees, endAngleDegrees);
        if (IsFullTurn(sweep))
            return CreateCone(frame, baseRadius, topRadius, height);
        ValidateFrame(frame);
        if (sweep < FullSweepThreshold && baseRadius >= 0 && double.IsFinite(baseRadius) &&
            topRadius >= 0 && double.IsFinite(topRadius))
        {
            RequireSolidDimension(height, nameof(height));
            var axisStart = frame.Origin;
            var axisEnd = axisStart.Along(frame.ZAxis, height);
            var radialDirection = RotationFrame(frame, startAngleDegrees % 360).XAxis;
            var rimStart = axisStart.Along(radialDirection, baseRadius);
            var rimEnd = axisEnd.Along(radialDirection, topRadius);
            var minimum = SolidEffectiveZero * (1 + rimEnd.MaximumMagnitude + rimStart.MaximumMagnitude);
            var sideLength = ProfileDistance(rimEnd, rimStart);
            var axisLength = ProfileDistance(axisEnd, axisStart);
            var modeledBase = ProfileDistance(rimStart, axisStart);
            var modeledTop = ProfileDistance(rimEnd, axisEnd);

            if (double.IsFinite(sideLength) && double.IsFinite(axisLength) &&
                double.IsFinite(modeledBase) && double.IsFinite(modeledTop))
            {
                if (modeledBase > minimum || modeledTop > minimum)
                {
                    // SolidCore checks the slanted profile side before the axial segment.
                    if (sideLength <= minimum)
                        throw new ConeSideTooShortException(sideLength, minimum);
                    if (axisLength <= minimum)
                        throw new ConeSideTooShortException(axisLength, minimum);
                }
                else if (sideLength > minimum && axisLength > minimum)
                    throw new ConeHasNoRadiusException(modeledBase, modeledTop, minimum);
            }
        }
        ValidateConeDimensions(baseRadius, topRadius, height);
        if (sweep >= FullSweepThreshold)
        {
            var startFrame = RotationFrame(frame, startAngleDegrees % 360);
            var surface = SurfaceOfRevolution3d.CreateCone(startFrame, baseRadius, topRadius, height)
                .ToBSplineSurface().Reparameterize(UnitParameters);
            return CreateConicSolid(startFrame, surface, baseRadius, topRadius, height);
        }
        Point3d bottomCenter = default, bottomRim = new(baseRadius, 0, 0);
        Point3d topCenter = new(0, height, 0), topRim = new(topRadius, height, 0);
        var profile = new List<BSplineCurve>(4);
        if (baseRadius > 0)
            profile.Add(ProfileLine(bottomCenter, bottomRim));
        profile.Add(ProfileLine(bottomRim, topRim));
        if (topRadius > 0)
            profile.Add(ProfileLine(topRim, topCenter));
        profile.Add(ProfileLine(topCenter, bottomCenter));
        return CreateCappedRevolution(frame, startAngleDegrees, sweep, profile);

        static double ProfileDistance(Point3d first, Point3d second) =>
            Math.Sqrt(first.OffsetFrom(second).LengthSquared);
    }

    /// <summary>Creates a circular cylindrical sector with planar radial faces for a partial turn.</summary>
    /// <param name="frame">The base center, axial Z direction, and zero-azimuth direction.</param>
    /// <param name="radius">The finite radius in model units, greater than 1e-12.</param>
    /// <param name="height">The finite axial height in model units, greater than 1e-12.</param>
    /// <param name="startAngleDegrees">The start azimuth from X toward Y in degrees.</param>
    /// <param name="endAngleDegrees">The end azimuth above the start by a positive sweep of at most 360 degrees.</param>
    /// <returns>A closed sector or the full cylinder.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension or angular interval is invalid.</exception>
    /// <exception cref="ConeSideTooShortException">A partial turn has a usable modeled radius but its modeled height is within the scaled profile tolerance.</exception>
    /// <exception cref="ConeHasNoRadiusException">The modeled radius is within the scaled profile tolerance for a partial turn with a usable side and axis.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateCylinder(Frame3d frame, double radius, double height, double startAngleDegrees, double endAngleDegrees)
    {
        RequireSolidDimension(radius, nameof(radius));
        return CreateCone(frame, radius, radius, height, startAngleDegrees, endAngleDegrees);
    }

    /// <summary>Creates a ring or horn toroidal sector with two radial disk faces for a partial turn.</summary>
    /// <param name="frame">The center, axis, and zero-azimuth direction.</param>
    /// <param name="majorRadius">The finite major radius in model units, greater than 1e-12.</param>
    /// <param name="minorRadius">The finite minor radius in model units, greater than 1e-12. A sweep below 359.99999 degrees requires it to be at most the major radius.</param>
    /// <param name="startAngleDegrees">The start azimuth from X toward Y in degrees.</param>
    /// <param name="endAngleDegrees">The end azimuth above the start by a positive sweep of at most 360 degrees.</param>
    /// <returns>A closed sector or the full toroidal B-rep.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A radius or angular interval is invalid, or a partial-turn disk crosses the axis.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateTorus(Frame3d frame, double majorRadius, double minorRadius, double startAngleDegrees, double endAngleDegrees)
    {
        var sweep = GetSweep(startAngleDegrees, endAngleDegrees);
        if (IsFullTurn(sweep))
            return CreateTorus(frame, majorRadius, minorRadius);
        ValidateFrame(frame);
        RequireSolidDimension(majorRadius, nameof(majorRadius));
        RequireSolidDimension(minorRadius, nameof(minorRadius));
        if (sweep >= FullSweepThreshold && minorRadius < majorRadius)
        {
            var start = RotationFrame(frame, startAngleDegrees % 360);
            return CreateTorus(MakeFrame(frame.Origin, start.YAxis, start.XAxis), majorRadius, minorRadius);
        }
        if (sweep < FullSweepThreshold && minorRadius > majorRadius)
            throw new ArgumentOutOfRangeException(nameof(minorRadius), "The rotation axis crosses the profile disk.");

        // The native meridian begins at the bottom of a ring and at the top of a horn.
        var direction = majorRadius == minorRadius ? 1 : -1;
        var circleFrame = MakeFrame(new(majorRadius, 0, 0), new(0, direction, 0), new(direction, 0, 0));
        var profile = new Circle3d(circleFrame, minorRadius).ToBSplineCurve();
        if (sweep >= FullSweepThreshold)
        {
            // Axis-touching and crossing profiles use the native nonanalytic full-turn route.
            var start = RotationFrame(frame, startAngleDegrees % 360);
            var generator = MapProfile(profile, point => new(point.X, 0, point.Y));
            var surface = BSplineSurface.CreateRevolutionSector(generator, Frame3d.Identity, new(0, 360))
                .SwapUV().Transform(Transform3d.FromFrame(start));
            return CreateDoublyPeriodicBody(surface);
        }
        return CreateCappedRevolution(frame, startAngleDegrees, sweep, [profile], reverseExterior: true);
    }

    private static Brep CreateCappedRevolution(Frame3d frame, double startDegrees, double sweepDegrees,
        IReadOnlyList<BSplineCurve> profile, bool reverseExterior = false)
    {
        var start = startDegrees % 360;
        var sweep = new ParameterInterval(0, sweepDegrees);
        var startFrame = RotationFrame(frame, start);
        var endFrame = RotationFrame(frame, start + sweepDegrees);
        var placement = Transform3d.FromFrame(startFrame);
        var radialStart = MakeFrame(frame.Origin, startFrame.XAxis, frame.ZAxis);
        var radialEnd = MakeFrame(frame.Origin, endFrame.XAxis, frame.ZAxis);
        var boundary = new SolidBoundary();
        var vertices = new SweepVertex[profile.Count];
        var startUses = new BrepEdgeUse[profile.Count];
        var endUses = new BrepEdgeUse[profile.Count];
        var radialBounds = Bounds2d.Empty;
        for (var i = 0; i < vertices.Length; i++)
        {
            var point = profile[i].ControlPoints[0];
            foreach (var control in profile[i].ControlPoints)
                radialBounds = radialBounds.Include(new Point2d(control.X, control.Y));
            if (point.X == 0)
            {
                var vertex = boundary.AddVertex(radialStart.ToWorld(point));
                vertices[i] = new(vertex, vertex, null, null);
                continue;
            }

            var arc = new CircularArc3d(new(Frame3d.Identity, point.X), 0, sweepDegrees * (Math.PI / 180)).ToBSplineCurve();
            var orbitFrame = startFrame.Translate(frame.ZAxis.Scale(point.Y));
            var world = MapProfile(arc, orbitFrame.ToWorld);
            ValidateCircularEdge(world);
            var orbit = boundary.AddRim(world, closed: false);
            vertices[i] = new(boundary.Start(orbit), boundary.End(orbit), orbit, arc);
        }

        for (var i = 0; i < profile.Count; i++)
        {
            var current = vertices[i];
            var next = vertices[(i + 1) % vertices.Length];
            var segment = profile[i];
            var from = segment.ControlPoints[0];
            var to = segment.ControlPoints[^1];
            var startEdge = boundary.AddSplineEdge(MapProfile(segment, radialStart.ToWorld), current.Start, next.Start);
            var onAxis = segment.Degree == 1 && from.X == 0 && to.X == 0;
            var endEdge = onAxis ? startEdge :
                boundary.AddSplineEdge(MapProfile(segment, radialEnd.ToWorld), current.End, next.End);
            startUses[i] = new(startEdge, false, reverseExterior ? MapProfile(segment, SwapCoordinates) : segment);
            endUses[i] = new(endEdge, false, reverseExterior ? segment : MapProfile(segment, SwapCoordinates));
            if (onAxis)
                continue;

            if (segment.Degree == 1 && from.Y == to.Y)
                AddAxialSector(boundary, startFrame, from, to, sweepDegrees, current, next, startEdge, endEdge);
            else
            {
                var generator = MapProfile(segment, point => new(point.X, 0, point.Y));
                var surface = BSplineSurface.CreateRevolutionSector(generator, Frame3d.Identity, sweep).Transform(placement);
                AddSweptFace(boundary, surface, current, next, startEdge, endEdge);
            }
        }

        AddRadialFace(radialStart, startUses, swap: reverseExterior);
        ReverseLoop(endUses);
        AddRadialFace(radialEnd, endUses, swap: !reverseExterior);
        return boundary.Build(reverseExterior);

        void AddRadialFace(Frame3d capFrame, BrepEdgeUse[] uses, bool swap)
        {
            var surface = swap
                ? CreatePlane(MakeFrame(frame.Origin, capFrame.YAxis, capFrame.XAxis),
                    new(radialBounds.Min.Y, radialBounds.Min.X, radialBounds.Max.Y, radialBounds.Max.X))
                : CreatePlane(capFrame, radialBounds);
            boundary.AddFace(surface, uses);
        }
    }

    private static void AddSweptFace(SolidBoundary boundary, BSplineSurface surface, SweepVertex lower, SweepVertex upper,
        BrepEdgeId? start, BrepEdgeId? end, bool transpose = false, IBrepFaceLabel? label = null,
        BrepSweepSurface3d? sweep = null, BrepFace? planarWall = null)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        Point3d a = new(u0, v0, 0), b = new(u1, v0, 0), c = new(u1, v1, 0), d = new(u0, v1, 0);
        if (transpose)
            (a, b, c, d) = (SwapCoordinates(a), SwapCoordinates(b), SwapCoordinates(c), SwapCoordinates(d));
        BrepTrim[] trims =
        [
            lower.Orbit is { } lowerEdge ? new(lowerEdge, null, false, new LineSegment3d(a, b))
                : new(null, lower.Start, false, new LineSegment3d(a, b)),
            new(end, end is null ? lower.End : null, false, new LineSegment3d(b, c)),
            upper.Orbit is { } upperEdge ? new(upperEdge, null, true, new LineSegment3d(d, c))
                : new(null, upper.Start, false, new LineSegment3d(c, d)),
            new(start, start is null ? lower.Start : null, true, new LineSegment3d(a, d))
        ];
        if (transpose)
        {
            Array.Reverse(trims);
            for (var i = 0; i < trims.Length; i++)
                trims[i] = trims[i] with { IsReversed = !trims[i].IsReversed };
            surface = surface.SwapUV();
            sweep = sweep?.WithSwappedParameters(surface);
            planarWall = planarWall?.SwapParameterAxes(preservePrimarySide: false);
        }
        if (planarWall is not null)
            boundary.AddTrimmedFaceLoops(planarWall, [new BrepLoop(trims)]);
        else
            boundary.AddTrimmedFace(surface, trims, label, sweep);
    }

    private static void AddAxialSector(SolidBoundary boundary, Frame3d frame, Point3d from, Point3d to, double sweepDegrees,
        SweepVertex lower, SweepVertex upper, BrepEdgeId start, BrepEdgeId end)
    {
        var bottom = from.X < to.X;
        var center = frame.ToWorld(new Point3d(0, 0, from.Y));
        var planeFrame = bottom ? MakeFrame(center, frame.YAxis, frame.XAxis) : MakeFrame(center, frame.XAxis, frame.YAxis);
        var radius = Math.Max(from.X, to.X);
        var surface = CreatePlane(planeFrame, new(-radius, -radius, radius, radius));
        var (sin, cos) = double.SinCosPi(sweepDegrees / 180);
        var trims = new List<BrepEdgeUse>(4);
        if (lower.Orbit is { } lowerEdge)
            trims.Add(new(lowerEdge, false, bottom ? MapProfile(lower.PlanarOrbit!, SwapCoordinates) : lower.PlanarOrbit!));
        trims.Add(new(end, false, new LineSegment3d(EndUv(from.X), EndUv(to.X))));
        if (upper.Orbit is { } upperEdge)
            trims.Add(new(upperEdge, true, bottom ? MapProfile(upper.PlanarOrbit!, SwapCoordinates) : upper.PlanarOrbit!));
        trims.Add(new(start, true, new LineSegment3d(StartUv(from.X), StartUv(to.X))));
        boundary.AddFace(surface, trims.ToArray());

        Point3d StartUv(double x) => bottom ? new(0, x, 0) : new(x, 0, 0);
        Point3d EndUv(double x) => bottom ? new(x * sin, x * cos, 0) : new(x * cos, x * sin, 0);
    }

    private static BSplineCurve ProfileLine(Point3d start, Point3d end) => new LineSegment3d(start, end).ToBSplineCurve();

    private static Frame3d RotationFrame(Frame3d frame, double degrees)
    {
        var (sin, cos) = double.SinCosPi(degrees / 180);
        return MakeFrame(frame.Origin, frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin)),
            frame.YAxis.Scale(cos).Subtract(frame.XAxis.Scale(sin)));
    }

    private static double GetSweep(double startAngleDegrees, double endAngleDegrees)
    {
        if (!double.IsFinite(startAngleDegrees))
            throw new ArgumentOutOfRangeException(nameof(startAngleDegrees));
        var sweep = endAngleDegrees - startAngleDegrees;
        if (!(sweep > SolidEffectiveZero && sweep <= 360 + 360 * SolidEffectiveZero))
            throw new ArgumentOutOfRangeException(nameof(endAngleDegrees));
        return sweep;
    }

    private static bool IsFullTurn(double sweep) => Math.Abs(sweep - 360) < 360 * SolidEffectiveZero;

    private readonly record struct SweepVertex(BrepVertexId Start, BrepVertexId End, BrepEdgeId? Orbit, BSplineCurve? PlanarOrbit);
}
