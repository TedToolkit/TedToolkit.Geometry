// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/procedural_sweep/path.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A profile carried along a G1 chain of straight and circular spline spans.</summary>
/// <remarks>U follows the trajectory in its original parameterization. V follows the profile.
/// The profile is given in the moving frame, whose X axis is the trajectory tangent.</remarks>
public sealed partial class ProceduralPathSweepSurface3d : ISurface3d
{
    private const double JointTolerance = 1e-8;
    private readonly PathSpan[] _spans;
    private readonly double[] _breaks;

    private ProceduralPathSweepSurface3d(BSplineCurve profile, BSplineCurve trajectory, PathSpan[] spans,
        double[] breaks, BSplineSurface form, double deviation)
    {
        Profile = profile;
        Trajectory = trajectory;
        _spans = spans;
        _breaks = breaks;
        NurbsForm = form;
        FormDeviationBound = deviation;
    }

    /// <summary>Gets the profile in the moving frame.</summary>
    public BSplineCurve Profile { get; }

    /// <summary>Gets the path followed by the origin of the moving frame.</summary>
    public BSplineCurve Trajectory { get; }

    /// <summary>Gets the tensor-product spline in the same U and V parameters.</summary>
    public BSplineSurface NurbsForm { get; }

    /// <summary>Gets the model-space bound on the pointwise separation of the definition and spline form.</summary>
    public double FormDeviationBound { get; }

    /// <summary>Constructs a frame-transport sweep and bounds the deviation of its spline form.</summary>
    /// <param name="profile">Control points expressed in the frame at the start of the trajectory.</param>
    /// <param name="trajectory">A spline of degree at most three. Circular spans require degree two and turn by less than half a revolution.</param>
    /// <param name="initialNormal">The direction projected perpendicular to the first tangent to obtain the frame's Z axis.</param>
    /// <param name="surface">The procedural surface and its spline form on success.</param>
    /// <returns>True for a regular supported path with a representable form. A closed path must also close its frame.</returns>
    /// <exception cref="ArgumentNullException">The profile or trajectory is null.</exception>
    public static bool TryCreate(BSplineCurve profile, BSplineCurve trajectory, Vector3d initialNormal,
        [NotNullWhen(true)] out ProceduralPathSweepSurface3d? surface)
    {
        ArgumentNullException.ThrowIfNull(profile);
        ArgumentNullException.ThrowIfNull(trajectory);
        surface = null;
        if (trajectory.Degree > 3 || !initialNormal.TryNormalizeDirection(out var normal))
            return false;

        var breaks = new List<double> { trajectory.DomainStart };
        foreach (var knot in trajectory.Knots)
        {
            if (knot > breaks[^1] && knot <= trajectory.DomainEnd)
                breaks.Add(knot);
        }

        try
        {
            var sections = new BSplineCurve[breaks.Count - 1];
            var spans = new PathSpan[sections.Length];
            var previousPosition = default(Point3d);
            var previousTangent = default(Vector3d);
            for (var i = 0; i < sections.Length; i++)
            {
                var section = trajectory.Extract(new(breaks[i], breaks[i + 1]));
                var (start, startDerivative) = section.EvaluateWithDerivative(breaks[i]);
                var (end, endDerivative) = section.EvaluateWithDerivative(breaks[i + 1], SplineKnotSide.Left);
                var size = Math.Max(start.OffsetFrom(default).Length, end.OffsetFrom(default).Length);
                var positionTolerance = 1e-11 * (1 + size);
                if (!startDerivative.TryNormalizeDirection(out var x) ||
                    !endDerivative.TryNormalizeDirection(out var endTangent) ||
                    i > 0 && (start.OffsetFrom(previousPosition).Length > positionTolerance ||
                        previousTangent.Subtract(x).Length > JointTolerance) ||
                    !TryReadMotion(section, start, end, x, endTangent, positionTolerance, out var circle, out var radialError))
                    return false;

                var transverse = normal.Subtract(x.Scale(normal.Dot(x)));
                if (!transverse.TryGetLengthAndDirection(out var length, out var z) || length <= 0.5)
                    return false;
                var span = new PathSpan(x, z.Cross(x), z, circle, radialError);
                sections[i] = section;
                spans[i] = span;
                normal = span.Transform(z, end);
                previousPosition = end;
                previousTangent = endTangent;
            }

            var startPoint = sections[0].ControlPoints[0];
            if (previousPosition.OffsetFrom(startPoint).Length <= 1e-9 * (1 + startPoint.OffsetFrom(default).Length) &&
                (spans[0].X.Subtract(previousTangent).Length > JointTolerance ||
                    spans[0].Z.Subtract(normal).Length > JointTolerance))
                return false;

            var clampedProfile = profile.Extract(new(profile.DomainStart, profile.DomainEnd));
            for (var i = clampedProfile.Degree + 1; i < clampedProfile.ControlPoints.Length; i++)
            {
                if (clampedProfile.Knots[i] == clampedProfile.Knots[i - clampedProfile.Degree])
                    return false;
            }
            if (!TryBuildForm(clampedProfile, sections, spans, breaks, out var form, out var deviation))
                return false;
            surface = new(profile, trajectory, spans, [.. breaks], form, deviation);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <inheritdoc />
    public Point3d Evaluate(double u, double v)
    {
        var span = FindSpan(u, SplineKnotSide.Right);
        var position = Trajectory.Evaluate(u);
        return position.Along(span.Place(Profile.Evaluate(v).OffsetFrom(default), position), 1);
    }

    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateWithDerivatives(u, v, SplineKnotSide.Right, SplineKnotSide.Right);

    /// <summary>Evaluates the definition and its first partials with explicit sides at interior knots.</summary>
    /// <param name="u">A finite parameter in the trajectory domain.</param>
    /// <param name="v">A finite parameter in the profile domain.</param>
    /// <param name="sideU">The trajectory side to use at an interior knot.</param>
    /// <param name="sideV">The profile side to use at an interior knot.</param>
    /// <returns>The position and partial derivatives in the original parameter units.</returns>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        var span = FindSpan(u, sideU);
        var (position, velocity) = Trajectory.EvaluateWithDerivative(u, sideU);
        var (section, derivative) = Profile.EvaluateWithDerivative(v, sideV);
        var offset = span.Place(section.OffsetFrom(default), position);
        if (span.Circle is { } circle)
        {
            var radial = ProjectRadial(position, circle);
            var axis = circle.Frame.ZAxis;
            var radius = radial.Length;
            var rate = axis.Dot(radial.Divide(radius).Cross(velocity)) / radius;
            velocity = velocity.Add(axis.Cross(offset).Scale(rate));
        }
        return (position.Along(offset, 1), velocity, span.Place(derivative, position));
    }

    private PathSpan FindSpan(double parameter, SplineKnotSide side)
    {
        var index = Array.BinarySearch(_breaks, parameter);
        return _spans[index < 0
            ? Math.Clamp(~index - 1, 0, _spans.Length - 1)
            : Math.Clamp(index - (side == SplineKnotSide.Left ? 1 : 0), 0, _spans.Length - 1)];
    }

    private static bool TryReadMotion(BSplineCurve section, Point3d start, Point3d end,
        Vector3d tangent, Vector3d endTangent, double tolerance, out Circle3d? circle, out double radialError)
    {
        circle = null;
        radialError = 0;
        if (!end.OffsetFrom(start).TryGetLengthAndDirection(out var length, out var chord) || !(length > tolerance))
            return false;

        var straight = true;
        var previous = start;
        foreach (var point in section.ControlPoints)
        {
            var delta = point.OffsetFrom(start);
            straight &= delta.Cross(chord).Length <= tolerance;
            if (point.OffsetFrom(previous).Dot(chord) < 0)
                return false;
            previous = point;
        }
        if (straight)
            return tangent.Subtract(chord).Length <= JointTolerance && endTangent.Subtract(chord).Length <= JointTolerance;

        var middle = section.DomainStart + (section.DomainEnd - section.DomainStart) / 2;
        if (section.Degree != 2 || !Circle3d.TryCreateThroughPoints(start, section.Evaluate(middle), end, out var arc) ||
            !(arc.Radius > tolerance) || tangent.Subtract(arc.Frame.YAxis).Length > JointTolerance)
            return false;
        var radialEnd = ProjectRadial(end, arc).Divide(arc.Radius);
        var angle = Math.Atan2(arc.Frame.YAxis.Dot(radialEnd), arc.Frame.XAxis.Dot(radialEnd));
        if (!(angle > 0 && angle < Math.PI - 1e-6) ||
            endTangent.Subtract(arc.Frame.ZAxis.Cross(radialEnd)).Length > JointTolerance)
            return false;
        foreach (var point in section.ControlPoints)
        {
            if (Math.Abs(point.OffsetFrom(arc.Center).Dot(arc.Frame.ZAxis)) > tolerance)
                return false;
        }

        radialError = BoundRadialError(section, arc);
        if (!(radialError <= 4 * tolerance / arc.Radius && radialError < 0.25))
            return false;
        circle = arc;
        return true;
    }

    private static Vector3d ProjectRadial(Point3d point, Circle3d circle)
    {
        var radial = point.OffsetFrom(circle.Center);
        var axis = circle.Frame.ZAxis;
        return radial.Subtract(axis.Scale(radial.Dot(axis)));
    }

    private readonly record struct PathSpan(
        Vector3d X, Vector3d Y, Vector3d Z, Circle3d? Circle, double RadialError)
    {
        internal Vector3d Place(Vector3d local, Point3d position, bool affine = false) =>
            Transform(X.Scale(local.X).Add(Y.Scale(local.Y)).Add(Z.Scale(local.Z)), position, affine);

        internal Vector3d Transform(Vector3d vector, Point3d position, bool affine = false)
        {
            if (Circle is not { } circle)
                return vector;
            var frame = circle.Frame;
            var radial = ProjectRadial(position, circle);
            var unit = radial.Divide(affine ? circle.Radius : radial.Length);
            return unit.Scale(vector.Dot(frame.XAxis))
                .Add(frame.ZAxis.Cross(unit).Scale(vector.Dot(frame.YAxis)))
                .Add(frame.ZAxis.Scale(vector.Dot(frame.ZAxis)));
        }
    }
}
