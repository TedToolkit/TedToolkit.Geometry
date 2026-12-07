// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/crv_offset.rs and spline classification in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal bool TryReadOffsetLine(double tolerance, out Vector3d chord)
    {
        var start = ControlPoints[0];
        chord = ControlPoints[^1].OffsetFrom(start);
        var length = chord.Length;
        if (!(length > 1e-12 && double.IsFinite(length)))
            return false;
        if (ControlPoints.Length == 2)
            return true;
        var direction = chord.Divide(length);
        foreach (var t in SplineKnots.SampleActiveSpans(Knots, Degree, 2 * Degree).AsSpan(1))
        {
            if (t == DomainEnd)
                break;
            var delta = Evaluate(t).OffsetFrom(start);
            var projected = delta.Dot(direction);
            if (projected < 0 || projected > length || delta.Subtract(direction.Scale(projected)).Length > tolerance ||
                delta.Length > length)
                return false;
        }
        return true;
    }

    internal bool TryReadOffsetCircle(double tolerance, out Circle3d circle, out double sweep)
    {
        circle = default;
        sweep = 0;
        var sites = SplineKnots.SampleActiveSpans(Knots, Degree, 2 * Degree);
        var samples = new Point3d[sites.Length];
        var anchor = ControlPoints[0];
        var center = default(Vector3d);
        var normal = default(Vector3d);
        var smallest = double.PositiveInfinity;
        var largest = 0d;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        for (var i = 0; i < sites.Length; i++)
        {
            Point3d p;
            try
            {
                p = EvaluateDerivatives(sites[i], derivatives);
            }
            catch (ArithmeticException)
            {
                return false;
            }
            var jet = new CurveDerivatives3d(p, derivatives[0], derivatives[1]);
            if (!jet.TryGetFrenetFrame(out var frenet) || frenet.Normal is not { } inward ||
                frenet.Binormal is not { } binormal)
                return false;
            var radius = 1 / frenet.Curvature;
            if (!double.IsFinite(radius))
                return false;
            smallest = Math.Min(smallest, radius);
            largest = Math.Max(largest, radius);
            if (largest - smallest > 2 * tolerance)
                return false;
            samples[i] = p;
            center = center.Add(p.OffsetFrom(anchor).Add(inward.Scale(radius)).Divide(sites.Length));
            normal = normal.Add(binormal.Divide(sites.Length));
        }
        var origin = anchor.Along(center, 1);
        if (!Frame3d.TryCreateFromStep(origin, normal, anchor.OffsetFrom(origin), out var frame))
            return false;
        smallest = double.PositiveInfinity;
        largest = 0;
        var mean = 0d;
        foreach (var point in samples)
        {
            var radial = point.OffsetFrom(origin);
            if (Math.Abs(radial.Dot(frame.ZAxis)) > tolerance)
                return false;
            var length = radial.Length;
            smallest = Math.Min(smallest, length);
            largest = Math.Max(largest, length);
            mean += length / samples.Length;
        }
        if (!(mean > 0 && double.IsFinite(mean)) || Math.Max(largest - mean, mean - smallest) > tolerance)
            return false;

        var end = ControlPoints[^1];
        var endRadial = end.OffsetFrom(origin);
        sweep = end.OffsetFrom(anchor).Length < tolerance ? Math.Tau :
            Math.Atan2(frame.YAxis.Dot(endRadial), frame.XAxis.Dot(endRadial));
        if (sweep < 0)
            sweep += Math.Tau;
        if (sweep == 0)
            return false;
        circle = new Circle3d(frame, mean);
        return true;
    }

    internal bool TryReadOffsetPlane(double tolerance, out Vector3d normal)
    {
        normal = default;
        if (ControlPoints.Length < 3 || TryReadOffsetLine(tolerance, out _))
            return false;
        var controls = ControlPoints;
        var main = default(Vector3d);
        var small = default(Vector3d);
        for (var i = 1; i < controls.Length - 1; i++)
        {
            if (!controls[i].OffsetFrom(controls[i - 1]).TryNormalizeDirection(out var a) ||
                !controls[i + 1].OffsetFrom(controls[i]).TryNormalizeDirection(out var b))
                continue;
            var cross = a.Cross(b);
            if (!cross.TryNormalizeDirection(out var direction))
                continue;
            var reference = main == default ? small : main;
            if (direction.Dot(reference) < 0)
                direction = direction.Scale(-1);
            if (cross.Length >= Math.Sin(Math.PI / 180))
                main = main.Add(direction);
            else
                small = small.Add(direction);
        }
        if (!(main == default ? small : main).TryNormalizeDirection(out normal))
            return false;
        var origin = controls[0];
        var mean = 0d;
        foreach (var point in controls)
            mean += point.OffsetFrom(origin).Dot(normal) / controls.Length;
        foreach (var point in controls)
            if (!(Math.Abs(point.OffsetFrom(origin).Dot(normal) - mean) <= tolerance))
                return false;
        return true;
    }

    internal BSplineCurve CreateSampledPlanarOffset(Vector3d normal, double distance, int degree,
        SurfaceOffsetParameterization mode, double tolerance, CancellationToken cancellationToken) =>
        ApproximatePlanarOffset(normal, distance, tolerance, degree, mode switch
        {
            SurfaceOffsetParameterization.Inherited => null,
            SurfaceOffsetParameterization.ChordLength => SplineInterpolationParameterization.ChordLength,
            SurfaceOffsetParameterization.Centripetal => SplineInterpolationParameterization.Centripetal,
            _ => SplineInterpolationParameterization.Uniform,
        }, cancellationToken: cancellationToken);

    /// <summary>Constructs an exact line or circular offset, or fits sampled offsets of a planar spline.</summary>
    /// <param name="planeNormal">A finite nonzero normal to the curve's plane.</param>
    /// <param name="distance">A finite signed offset in model units.</param>
    /// <param name="tolerance">A finite positive tolerance for choosing samples and simplifying the fit.</param>
    /// <param name="degree">The positive free-form fit degree. Circular offsets use degree two, four, or five.</param>
    /// <param name="parameterization">The fitting mode. Null uses the original sample parameters.</param>
    /// <param name="constrainEndpointTangents">Use the source endpoint derivatives to constrain the free-form fit.</param>
    /// <param name="cancellationToken">Cancels sampling and knot simplification.</param>
    /// <returns>The offset spline. Analytic offsets use their natural domain and free-form fits retain the active domain.</returns>
    /// <remarks>
    /// For a free-form or straight curve, positive distance follows the plane normal crossed with the unit tangent.
    /// On a recognized circle, positive distance increases the radius. The fit assumes a planar curve with a continuous
    /// tangent direction and uses sampled estimates for the fitting tolerance.
    /// </remarks>
    /// <exception cref="ArgumentException">The normal or another argument is invalid.</exception>
    /// <exception cref="ArithmeticException">Finite sample positions, a supported sample count, or a fit cannot be obtained.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BSplineCurve ApproximatePlanarOffset(Vector3d planeNormal, double distance, double tolerance, int degree = 3,
        SplineInterpolationParameterization? parameterization = null, bool constrainEndpointTangents = false,
        CancellationToken cancellationToken = default)
    {
        if (!planeNormal.TryNormalizeDirection(out var normal))
            throw new ArgumentException("A finite nonzero plane normal is required.", nameof(planeNormal));
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (degree < (constrainEndpointTangents ? 2 : 1) || degree > short.MaxValue)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (parameterization is { } spacing && !Enum.IsDefined(spacing))
            throw new ArgumentOutOfRangeException(nameof(parameterization));
        cancellationToken.ThrowIfCancellationRequested();
        var source = IsClamped ? this : Extract(new(DomainStart, DomainEnd));
        return source.CreatePlanarOffset(normal, distance, degree, parameterization, constrainEndpointTangents, tolerance, cancellationToken);
    }

    private BSplineCurve CreatePlanarOffset(Vector3d normal, double distance, int degree,
        SplineInterpolationParameterization? parameterization, bool constrainEndpointTangents, double tolerance,
        CancellationToken cancellationToken)
    {
        const double modelTolerance = 1e-7;
        if (TryReadOffsetLine(modelTolerance, out var chord))
        {
            if (!normal.Cross(chord).TryNormalizeDirection(out var direction))
                throw new ArithmeticException("The profile line has no direction in the offset plane.");
            var start = Move(ControlPoints[0], direction, distance);
            var end = Move(ControlPoints[^1], direction, distance);
            return new BSplineCurve(1, [start, end], [0, 0, 1, 1]);
        }
        if (TryReadOffsetCircle(modelTolerance, out var circle, out var sweep))
        {
            var radius = circle.Radius + distance;
            var frame = circle.Frame;
            if (radius < 0 && !Frame3d.TryCreateFromStep(circle.Center, frame.ZAxis, frame.XAxis.Scale(-1), out frame))
                throw new ArithmeticException("The circular profile frame cannot be represented.");
            var representation = degree switch
            {
                4 => CircularSplineDegree.Quartic,
                5 => CircularSplineDegree.Quintic,
                _ => CircularSplineDegree.Quadratic,
            };
            return new CircularArc3d(new Circle3d(frame, Math.Abs(radius)), 0, sweep).ToBSplineCurve(representation);
        }

        var fit = FitSampledPlanarOffset(normal, distance, degree, parameterization, constrainEndpointTangents, tolerance, cancellationToken);
        var result = fit.SimplifySampledPolynomial(tolerance, constrainEndpointTangents && degree == 2, cancellationToken);
        return parameterization.HasValue ? result.Reparameterize(new(DomainStart, DomainEnd)) : result;
    }

    private BSplineCurve FitSampledPlanarOffset(Vector3d normal, double distance, int degree,
        SplineInterpolationParameterization? parameterization, bool constrainEndpointTangents, double tolerance,
        CancellationToken cancellationToken)
    {
        var breaks = SplineKnots.SampleActiveSpans(Knots, Degree, 1);
        var rate = Math.Pow(tolerance, degree == 1 ? -.5 : -.34);
        var minimum = Math.Ceiling(rate * 2 * degree) * (breaks.Length - 1);
        var limit = (int)Math.Clamp(4 * minimum, 16_384, 1 << 17);
        if (minimum > limit)
            throw new ArithmeticException("The planar offset requires too many samples.");

        var sites = new List<double> { breaks[0] };
        var divisions = checked(10 * Degree);
        for (var i = 1; i < breaks.Length; i++)
        {
            var start = breaks[i - 1];
            var end = breaks[i];
            var width = ScaledNumber.From(end - start);
            var widthSquared = width.Multiply(width);
            var maximum = 0d;
            for (var j = 0; j <= divisions; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var parameter = double.Lerp(start, end, j / (double)divisions);
                var side = j == divisions ? SplineKnotSide.Left : SplineKnotSide.Right;
                if (!TryEvaluatePlanarOffsetDerivatives(parameter, distance, normal, out _, out var acceleration, side))
                    throw new ArithmeticException("The offset profile derivatives cannot be resolved at a sample.");
                var measure = ScaledVector3d.From(acceleration).Length.Multiply(widthSquared).ToDouble();
                maximum = Math.Max(maximum, measure);
            }
            var requested = Math.Max(degree, Math.Ceiling(rate * Math.Max(2 * degree, Math.Sqrt(.125 * maximum))));
            if (!(requested <= limit - (sites.Count - 1)))
                throw new ArithmeticException("The planar offset requires too many samples.");
            var count = (int)requested;
            for (var j = 1; j < count; j++)
            {
                var parameter = double.Lerp(start, end, j / (double)count);
                if (!(sites[^1] < parameter && parameter < end))
                    throw new ArithmeticException("The planar offset sample parameters cannot be separated.");
                sites.Add(parameter);
            }
            sites.Add(end);
        }
        var points = new Point3d[sites.Count];
        var startDerivative = default(Vector3d);
        var endDerivative = default(Vector3d);
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sample = EvaluateWithDerivative(sites[i]);
            if (!sample.Derivative.TryNormalizeDirection(out var tangent))
                throw new ArithmeticException("The offset profile has a stationary sample.");
            points[i] = Move(sample.Point, normal.Cross(tangent), distance);
            if (i == 0)
                startDerivative = parameterization.HasValue ? tangent : sample.Derivative;
            if (i == points.Length - 1)
                endDerivative = parameterization.HasValue ? tangent : sample.Derivative;
        }
        var parameters = parameterization is { } spacing ? GetInterpolationParameters(points, spacing, minimumChordLength: 0) : sites.ToArray();
        if (!constrainEndpointTangents)
            return Interpolate(points, parameters, degree);
        if (parameterization.HasValue)
        {
            var length = GetSamplePolygonLength(points);
            startDerivative = startDerivative.Scale(length);
            endDerivative = endDerivative.Scale(length);
        }
        return InterpolateWithEndpointConstraints(points, new(startDerivative), new(endDerivative), degree, parameters).Curve;
    }

    private static Point3d Move(Point3d point, Vector3d direction, double amount)
    {
        var moved = point.Along(direction, amount);
        return moved.IsFinite ? moved : throw new ArithmeticException("The displaced profile exceeds finite double precision.");
    }
}
