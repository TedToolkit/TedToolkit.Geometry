// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CreateCrossBoundaryDerivCrv, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Builds a transverse first-partial field from a boundary spline and endpoint data.</summary>
    /// <param name="boundary">The boundary with nonzero endpoint tangents and interior knot multiplicities below its degree.</param>
    /// <param name="startNormal">The surface normal direction at the boundary start.</param>
    /// <param name="endNormal">The surface normal direction at the boundary end.</param>
    /// <param name="startDerivative">The prescribed transverse vector at the start of the field.</param>
    /// <param name="endDerivative">The prescribed transverse vector at the end of the field.</param>
    /// <returns>A spline whose Cartesian coordinates describe the transverse vector field.</returns>
    /// <remarks>
    /// The blend uses the boundary derivative and the interpolated transverse directions
    /// formed by the normal crossed with the tangent at each end. Its two coefficient functions
    /// interpolate linearly. The output uses [0, 1] for a polynomial line or a knot interval of
    /// width at most one. Otherwise it uses the full input knot interval, including any polynomial
    /// exterior knots. Boundary derivatives are computed in the original parameter units.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The boundary is null.</exception>
    /// <exception cref="ArgumentException">The input lacks a supported spline basis or a finite endpoint frame.</exception>
    /// <exception cref="ArithmeticException">The resulting field exceeds the finite coordinate, knot, or weight range.</exception>
    public static BSplineCurve CreateCrossBoundaryDerivativeCurve(BSplineCurve boundary,
        Vector3d startNormal, Vector3d endNormal, Vector3d startDerivative, Vector3d endDerivative)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        if (!startDerivative.IsFinite || !endDerivative.IsFinite)
            throw new ArgumentException("The prescribed endpoint derivative vectors must be finite.");

        var sourceKnots = boundary.Knots;
        var degree = boundary.Degree;
        var rational = !boundary.Weights.IsEmpty;
        if (rational && (sourceKnots[0] != boundary.DomainStart || sourceKnots[^1] != boundary.DomainEnd))
            throw new ArgumentException("A rational boundary must be clamped at both endpoints.", nameof(boundary));

        var interior = new List<double>();
        for (var i = degree + 1; i < boundary.ControlPoints.Length;)
        {
            var next = i + 1;
            while (sourceKnots[next] == sourceKnots[i])
                next++;
            if (next - i >= degree)
                throw new ArgumentException("The derivative field requires interior knot multiplicities below the boundary degree.", nameof(boundary));
            interior.Add(sourceKnots[i]);
            i = next;
        }

        var domain = new ParameterInterval(sourceKnots[0], sourceKnots[^1]);
        var targetDegree = rational ? checked(2 * degree + 3) : Math.Max(2, degree);
        var prepared = rational ? boundary.InsertKnots(interior.ToArray()) : boundary;
        var source = GetCrossFieldControls(prepared, rational);
        var basisDegree = rational ? degree : degree - 1;
        var basisKnots = rational ? prepared.Knots.ToArray() : sourceKnots[1..^1].ToArray();
        var startTangent = rational
            ? ScaledVector3d.From(boundary.EvaluateWithDerivative(boundary.DomainStart).Derivative)
            : EvaluateCrossFieldEnd(source, basisKnots, basisDegree, domain.Min, atStart: true).Coordinates;
        var endTangent = rational
            ? ScaledVector3d.From(boundary.EvaluateWithDerivative(boundary.DomainEnd).Derivative)
            : EvaluateCrossFieldEnd(source, basisKnots, basisDegree, domain.Max, atStart: false).Coordinates;
        var start = CrossFieldFrame(startNormal, startTangent, startDerivative);
        var end = CrossFieldFrame(endNormal, endTangent, endDerivative);

        // The native derivative polygon clamps the trimmed basis at the full knot interval.
        basisKnots.AsSpan(0, basisDegree + 1).Fill(domain.Min);
        basisKnots.AsSpan(basisKnots.Length - basisDegree - 1).Fill(domain.Max);
        var (knots, _) = SplineDegreeElevation.Prepare(basisKnots, basisDegree, targetDegree);
        var controls = new SurfaceTaylorControl[knots.Length - targetDegree - 1];
        if (basisDegree == 0)
        {
            var line = BuildCrossFieldBezier(source, degree, targetDegree, rational, start, end, domain, domain.Min, domain.Max);
            line.CopyTo(controls, 0);
        }
        else
        {
            var bezier = new SurfaceTaylorControl[basisDegree + 1];
            var carry = new SurfaceTaylorControl[basisDegree + 1];
            var elevated = new SurfaceTaylorControl[targetDegree + 1];
            SurfaceTaylorControl[] span = [];
            var cachedStart = double.NaN;
            SplineDegreeElevation.TransformSection<SurfaceTaylorControl, SurfaceTaylorControl>(
                basisKnots, source, knots, controls, bezier, carry, elevated, Transform);

            SurfaceTaylorControl Transform(ReadOnlySpan<SurfaceTaylorControl> polygon, int _, int row,
                double spanStart, double spanEnd)
            {
                if (polygon.Length == 1)
                {
                    var atStart = spanStart == domain.Min;
                    var endpoint = atStart ? start : end;
                    if (rational)
                    {
                        var tangent = atStart ? startTangent : endTangent;
                        var weight = polygon[0].Weight.Multiply(polygon[0].Weight);
                        return CrossFieldEndpoint(endpoint, tangent).Scale(weight) with { Weight = weight };
                    }
                    return polygon[0].Scale(endpoint.TangentScale).Add(endpoint.Direction.Scale(endpoint.CrossScale));
                }
                if (cachedStart != spanStart)
                {
                    span = BuildCrossFieldBezier(polygon, degree, targetDegree, rational, start, end, domain, spanStart, spanEnd);
                    cachedStart = spanStart;
                }
                return span[row];
            }
        }

        BSplineCurve result;
        if (rational)
        {
            controls[0] = CreateWeightedTaylorControl(startDerivative.AsPoint(), controls[0].Weight);
            controls[^1] = CreateWeightedTaylorControl(endDerivative.AsPoint(), controls[^1].Weight);
            result = ProjectPositiveCurveControls(targetDegree, knots, controls);
        }
        else
        {
            var points = Array.ConvertAll(controls, static point => point.ToVector().AsPoint());
            points[0] = startDerivative.AsPoint();
            points[^1] = endDerivative.AsPoint();
            result = new(targetDegree, points, knots);
        }
        return basisDegree == 0 || domain.Length <= 1 ? result.Reparameterize(new(0, 1)) : result;
    }

    private static SurfaceTaylorControl[] GetCrossFieldControls(BSplineCurve boundary, bool rational)
    {
        var points = boundary.ControlPoints;
        if (rational)
        {
            var result = new SurfaceTaylorControl[points.Length];
            for (var i = 0; i < result.Length; i++)
            {
                var weight = ScaledNumber.From(boundary.Weights[i]);
                var offset = PositionOffset(points[i], points[0]).Scale(weight);
                result[i] = new(offset.X, offset.Y, offset.Z, weight);
            }
            return result;
        }

        var degree = boundary.Degree;
        var knots = boundary.Knots;
        var controls = new SurfaceTaylorControl[points.Length - 1];
        for (var i = 0; i < controls.Length; i++)
        {
            var width = knots[i + degree + 1] - knots[i + 1];
            if (width <= 0)
                throw new ArgumentException("The boundary has a collapsed derivative control interval.", nameof(boundary));
            var factor = ScaledNumber.From(degree).Divide(ScaledNumber.From(width));
            var delta = PositionOffset(points[i + 1], points[i]).Scale(factor);
            controls[i] = new(delta.X, delta.Y, delta.Z, default);
        }
        return controls;
    }

    private static SurfaceTaylorControl EvaluateCrossFieldEnd(SurfaceTaylorControl[] controls,
        ReadOnlySpan<double> knots, int degree, double parameter, bool atStart)
    {
        var index = atStart ? 0 : controls.Length - 1;
        if (degree == 0 || parameter == knots[atStart ? degree : controls.Length])
            return controls[index];
        var first = SplineBasis.FindSpan(knots, degree, parameter) - degree;
        var buffer = controls.AsSpan(first, degree + 1).ToArray();
        var tuple = new double[degree];
        tuple.AsSpan().Fill(parameter);
        return SplineControlNet.Blossom<SurfaceTaylorControl>(knots, first, tuple, buffer);
    }

    private static CrossFieldEnd CrossFieldFrame(Vector3d normal, ScaledVector3d tangent, Vector3d requested)
    {
        if (!normal.TryNormalizeDirection(out var unitNormal) || tangent.IsZero)
            throw new ArgumentException("Each endpoint needs a finite normal and a nonzero boundary tangent.");
        var length = tangent.Length;
        var unitTangent = tangent.Unit(length);
        if (!unitNormal.Cross(unitTangent).TryNormalizeDirection(out var transverse))
            throw new ArgumentException("An endpoint normal is parallel to the boundary tangent.");

        var input = ScaledVector3d.From(requested);
        var inTangent = input.Dot(ScaledVector3d.From(unitTangent));
        var inTransverse = input.Dot(ScaledVector3d.From(transverse));
        var offPlane = input.Dot(ScaledVector3d.From(unitTangent.Cross(transverse))).Multiply(ScaledNumber.From(.5));
        // Native skew-line intersections use the midpoint of the closest pair.
        return new(SignedLength(inTangent, offPlane).Divide(length), SignedLength(inTransverse, offPlane),
            CreateWeightedTaylorControl(transverse.AsPoint(), ScaledNumber.From(1)));

        static ScaledNumber SignedLength(ScaledNumber inPlane, ScaledNumber offset)
        {
            var length = inPlane.Multiply(inPlane).Add(offset.Multiply(offset)).SquareRoot();
            return inPlane.Significand < 0 ? default(ScaledNumber).Subtract(length) : length;
        }
    }

    private static SurfaceTaylorControl CrossFieldEndpoint(CrossFieldEnd endpoint, ScaledVector3d tangent)
    {
        var scaled = tangent.Scale(endpoint.TangentScale);
        return new SurfaceTaylorControl(scaled.X, scaled.Y, scaled.Z, default).Add(endpoint.Direction.Scale(endpoint.CrossScale));
    }

    private static SurfaceTaylorControl[] BuildCrossFieldBezier(ReadOnlySpan<SurfaceTaylorControl> polygon,
        int boundaryDegree, int targetDegree, bool rational, CrossFieldEnd start, CrossFieldEnd end,
        ParameterInterval domain, double lower, double upper)
    {
        var a = start.Blend(end, (lower - domain.Min) / domain.Length);
        var b = start.Blend(end, (upper - domain.Min) / domain.Length);
        SurfaceTaylorControl[] scales = [new(default, default, default, a.TangentScale), new(default, default, default, b.TangentScale)];
        SurfaceTaylorControl[] transverse =
        [
            a.Direction.Scale(a.CrossScale),
            a.Direction.Scale(b.CrossScale).Add(b.Direction.Scale(a.CrossScale)).Scale(ScaledNumber.From(.5)),
            b.Direction.Scale(b.CrossScale),
        ];
        ReadOnlySpan<SurfaceTaylorControl> derivative = polygon;
        SurfaceTaylorControl[] weights = [];
        if (rational)
        {
            var rates = new SurfaceTaylorControl[boundaryDegree];
            var scale = ScaledNumber.From(boundaryDegree).Divide(ScaledNumber.From(upper - lower));
            for (var i = 0; i < rates.Length; i++)
                rates[i] = polygon[i + 1].Subtract(polygon[i]).Scale(scale);
            derivative = MultiplyCrossFieldBezier(rates, polygon, static (d, c) => new(
                ScaledNumber.DifferenceOfProducts(d.X, c.Weight, c.X, d.Weight),
                ScaledNumber.DifferenceOfProducts(d.Y, c.Weight, c.Y, d.Weight),
                ScaledNumber.DifferenceOfProducts(d.Z, c.Weight, c.Z, d.Weight), default));
            weights = MultiplyCrossFieldBezier(polygon, polygon,
                static (left, right) => new(default, default, default, left.Weight.Multiply(right.Weight)));
            transverse = MultiplyCrossFieldBezier(transverse, weights, static (point, weight) => point.Scale(weight.Weight));
        }

        var tangential = MultiplyCrossFieldBezier(derivative, scales, static (point, scale) => point.Scale(scale.Weight));
        var result = new SurfaceTaylorControl[targetDegree + 1];
        for (var i = 0; i < result.Length; i++)
        {
            var position = SplineDegreeElevation.ElevateBernsteinControl<SurfaceTaylorControl>(tangential, targetDegree, i)
                .Add(SplineDegreeElevation.ElevateBernsteinControl<SurfaceTaylorControl>(transverse, targetDegree, i));
            var weight = rational
                ? SplineDegreeElevation.ElevateBernsteinControl<SurfaceTaylorControl>(weights, targetDegree, i).Weight
                : default;
            result[i] = position with { Weight = weight };
        }
        return result;
    }

    private static SurfaceTaylorControl[] MultiplyCrossFieldBezier(ReadOnlySpan<SurfaceTaylorControl> first,
        ReadOnlySpan<SurfaceTaylorControl> second, Func<SurfaceTaylorControl, SurfaceTaylorControl, SurfaceTaylorControl> multiply)
    {
        var result = new SurfaceTaylorControl[first.Length + second.Length - 1];
        var work = Math.Min(first.Length, second.Length);
        Span<double> blends = work <= 64 ? stackalloc double[work] : new double[work];
        for (var i = 0; i < result.Length; i++)
        {
            var lower = SplineControlNet.FillProductWeights(first.Length - 1, second.Length - 1, i, blends, out var count);
            for (var j = 0; j < count; j++)
            {
                var index = lower + j;
                result[i] = result[i].Add(multiply(first[index], second[i - index]).Scale(ScaledNumber.From(blends[j])));
            }
        }
        return result;
    }

    private readonly record struct CrossFieldEnd(ScaledNumber TangentScale, ScaledNumber CrossScale, SurfaceTaylorControl Direction)
    {
        internal CrossFieldEnd Blend(CrossFieldEnd other, double fraction)
        {
            var left = ScaledNumber.From(1 - fraction);
            var right = ScaledNumber.From(fraction);
            return new(TangentScale.Multiply(left).Add(other.TangentScale.Multiply(right)),
                CrossScale.Multiply(left).Add(other.CrossScale.Multiply(right)),
                SurfaceTaylorControl.Blend(Direction, other.Direction, fraction));
        }
    }
}
