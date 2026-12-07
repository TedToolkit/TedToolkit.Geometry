// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_3D_SIGNED_DIRECTED_MAXIMIZE in SmSurfacePointSolve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls maximum signed support searches on a bounded spline surface.</summary>
/// <param name="CoordinateTolerance">A finite nonnegative tolerance in signed model-space units.</param>
/// <param name="SingleResult">Returns one best component. A continuous component retains its extent.</param>
/// <param name="MinimumSignedCoordinate">An optional finite lower bound for the signed support.</param>
public readonly record struct SurfaceDirectionalSearchOptions(double CoordinateTolerance = 0, bool SingleResult = false,
    double? MinimumSignedCoordinate = null);

/// <summary>An isolated or continuous maximum of the signed coordinate along a direction.</summary>
/// <param name="Parameters">The original UV rectangle of the component.</param>
/// <param name="Point">The evaluated original surface point at the lower parameter pair.</param>
/// <param name="SignedCoordinate">The component of the surface point along the unit search direction.</param>
public readonly record struct SurfaceDirectionalMaximum(Bounds2d Parameters, Point3d Point, double SignedCoordinate)
{
    /// <summary>Gets whether the component contains more than one parameter pair.</summary>
    public bool IsRange => Parameters.Width > 0 || Parameters.Height > 0;
}

public sealed partial class BSplineSurface
{
    /// <summary>Finds the maximum signed coordinates of a bounded spline surface along a direction.</summary>
    /// <param name="direction">A finite nonzero direction. Its magnitude does not affect the result.</param>
    /// <param name="options">Controls tolerance, best-result selection, and the optional signed lower bound.</param>
    /// <param name="domain">The closed UV rectangle, or null for the natural domain.</param>
    /// <returns>Maximum witnesses and supported constant-coordinate components in increasing UV order.</returns>
    /// <remarks>The coordinate is measured from the world origin. Reversing the direction finds the opposite support.</remarks>
    /// <exception cref="ArgumentException">The direction is zero or nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The options or domain are invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or the signed coordinate cannot be resolved in finite double precision.</exception>
    public SurfaceDirectionalMaximum[] FindDirectionalMaxima(Vector3d direction, SurfaceDirectionalSearchOptions options = default,
        Bounds2d? domain = null)
    {
        if (!direction.TryNormalizeDirection(out var axis))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));
        if (!(options.CoordinateTolerance >= 0 && double.IsFinite(options.CoordinateTolerance)) ||
            options.MinimumSignedCoordinate is { } minimum && !double.IsFinite(minimum))
            throw new ArgumentOutOfRangeException(nameof(options));
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        var origin = _controlPoints[0];
        var (coordinates, shift) = ReadDirectionalCoordinates(origin, axis);
        var tolerance = Normalize(ScaledNumber.From(options.CoordinateTolerance));
        var scoreLimit = double.PositiveInfinity;
        if (options.MinimumSignedCoordinate is { } limit)
        {
            var anchor = ProjectCoordinate(origin, default, axis);
            scoreLimit = -Normalize(ScaledNumber.From(limit).Subtract(anchor).Subtract(ScaledNumber.From(options.CoordinateTolerance)));
        }
        var search = new DropSearch(this, default, bounds, SurfacePointQuery.Farthest, 1, tolerance, null,
            new SurfacePointSearchOptions(SurfacePointQuery.Farthest, SingleResult: options.SingleResult),
            new DirectionalSearchNet(coordinates, scoreLimit, ReadDirectionalControlNetSeed(bounds, coordinates)));
        return search.SolveDirectionalParameters().Select(ReadMaximum).ToArray();

        double Normalize(ScaledNumber number) => new ScaledNumber(number.Significand, number.Exponent - shift).ToDouble();

        SurfaceDirectionalMaximum ReadMaximum(Bounds2d parameters)
        {
            var point = Evaluate(parameters.Min.X, parameters.Min.Y);
            var coordinate = ProjectCoordinate(point, default, axis).ToDouble();
            if (!double.IsFinite(coordinate))
                throw new ArithmeticException("The signed surface coordinate exceeds the finite double-precision range.");
            return new(parameters, point, coordinate);
        }
    }

    private (double[] Coordinates, long Shift) ReadDirectionalCoordinates(Point3d origin, Vector3d axis)
    {
        var relative = new ScaledNumber[_controlPoints.Length];
        var largest = default(ScaledNumber);
        for (var i = 0; i < relative.Length; i++)
        {
            relative[i] = ProjectCoordinate(_controlPoints[i], origin, axis);
            if (!relative[i].MagnitudeWithin(largest))
                largest = relative[i];
        }
        var shift = largest.Exponent;
        var coordinates = new double[relative.Length];
        for (var i = 0; i < relative.Length; i++)
            coordinates[i] = new ScaledNumber(relative[i].Significand, relative[i].Exponent - shift).ToDouble();
        return (coordinates, shift);
    }

    internal Point2d ReadDirectionalControlNetSeed(Vector3d direction, Bounds2d bounds)
    {
        if (!direction.TryNormalizeDirection(out var axis))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));
        return ReadDirectionalControlNetSeed(bounds, ReadDirectionalCoordinates(_controlPoints[0], axis).Coordinates);
    }

    private Point2d ReadDirectionalControlNetSeed(Bounds2d bounds, double[] coordinates)
    {
        var strongest = 0;
        for (var i = 1; i < coordinates.Length; i++)
            if (coordinates[i] > coordinates[strongest])
                strongest = i;
        var (u, v) = ChooseControlNetSeam(strongest / _countV, strongest % _countV, default, 1, coordinates);
        return bounds.Clamp(GetGrevilleCoordinates(u, v));
    }

    private static ScaledNumber ProjectCoordinate(Point3d point, Point3d origin, Vector3d axis)
    {
        var x = Product(point.X, origin.X, axis.X);
        var y = Product(point.Y, origin.Y, axis.Y);
        var z = Product(point.Z, origin.Z, axis.Z);
        // Cancel the largest contributions first so a remaining small coordinate can survive the sum.
        if (x.MagnitudeWithin(y))
            (x, y) = (y, x);
        if (y.MagnitudeWithin(z))
            (y, z) = (z, y);
        if (x.MagnitudeWithin(y))
            (x, y) = (y, x);
        return Math.Sign(x.Significand) == Math.Sign(y.Significand) && Math.Sign(z.Significand) != Math.Sign(x.Significand)
            ? x.Add(z).Add(y)
            : x.Add(y).Add(z);

        static ScaledNumber Product(double value, double reference, double direction) =>
            ScaledNumber.From(value).Subtract(ScaledNumber.From(reference)).Multiply(ScaledNumber.From(direction));
    }

    private sealed record DirectionalSearchNet(double[] Coordinates, double ScoreLimit, Point2d Seed);

    private sealed partial class DropPatch
    {
        public double UpperSignedCoordinate()
        {
            var upper = double.NegativeInfinity;
            foreach (var control in controls)
                upper = Math.Max(upper, control.Point.X);
            return upper;
        }

        public (bool U, bool V) GetIndependentDirectionalAxes()
        {
            var independentU = IsConstantAlong(alongU: true);
            var independentV = IsConstantAlong(alongU: false);
            var possibleU = !independentU;
            var possibleV = !independentV;
            foreach (var (u, v) in DistanceSamples)
            {
                if (!possibleU && !possibleV)
                    return (independentU, independentV);
                var jet = Evaluate(u, v);
                possibleU &= Math.Abs(jet.U.X) <= 128 * DropRoundoff;
                possibleV &= Math.Abs(jet.V.X) <= 128 * DropRoundoff;
            }
            if (!possibleU && !possibleV)
                return (independentU, independentV);
            var coefficients = Array.ConvertAll(controls, control => new DistanceControl(control.Numerator.X, control.Weight));
            return (independentU || possibleU && HasCommonRatio(coefficients, degreeU, degreeV, alongU: true),
                independentV || possibleV && HasCommonRatio(coefficients, degreeU, degreeV, alongU: false));
        }

        public IEnumerable<ParameterInterval> FindDirectionalEdgeCandidates(bool alongU, bool upper)
        {
            var degree = alongU ? degreeU : degreeV;
            var stride = alongU ? CountV : 1;
            var start = upper ? alongU ? degreeV : degreeU * CountV : 0;
            var numerator = new double[degree + 1];
            var weights = new double[degree + 1];
            var anchor = controls[start].Point.X;
            var flat = true;
            var polynomial = true;
            for (var i = 0; i <= degree; i++)
            {
                var control = controls[start + i * stride];
                weights[i] = control.Weight;
                numerator[i] = Math.FusedMultiplyAdd(-anchor, control.Weight, control.Numerator.X);
                flat &= Math.Abs(numerator[i]) <= 32 * DropRoundoff * Math.Max(Math.Abs(anchor * control.Weight), Math.Abs(control.Numerator.X));
                polynomial &= control.Weight == weights[0];
            }
            return flat ? [new ParameterInterval(0, 1)] :
                BSplineCurve.DirectedStationaryParameters(0, 1, numerator, weights, polynomial).Select(parameter => new ParameterInterval(parameter));
        }
    }
}
