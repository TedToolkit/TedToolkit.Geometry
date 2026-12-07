// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts CalculateCrossBoundaryDerivative and N_CrossBoundDerivCrvNurbsSrf in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Constructs the exact cross-boundary first partial as a spline curve of Cartesian vectors.</summary>
    /// <param name="side">One side of the active parameter rectangle.</param>
    /// <returns>A curve whose coordinates are the partial in the increasing fixed parameter direction, indexed by the varying parameter.</returns>
    /// <remarks>Both endpoints of the fixed axis use derivatives from inside the active rectangle. The vector sign follows increasing U or V at either end.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The value does not identify a single boundary side.</exception>
    /// <exception cref="ArithmeticException">The derivative controls or rational weights cannot be represented.</exception>
    public BSplineCurve CreateCrossBoundaryDerivativeCurve(SurfaceBoundarySides side)
    {
        var (fixedU, degree, jets, points, _) = GetBoundaryDerivativeControls(side);
        var knots = fixedU ? KnotsV : KnotsU;
        return jets.Length != 0 ? BuildRationalBoundaryDerivative(knots, degree, jets) :
            BSplineCurve.CreateUnclamped(degree, points, knots);
    }

    /// <summary>Constructs a spline of numerator and weight rates at a surface boundary.</summary>
    /// <param name="side">The boundary where the cross-boundary partial is taken from inside the surface.</param>
    /// <returns>The derivative of the homogeneous control net in the increasing fixed-axis direction.</returns>
    /// <remarks>The curve is indexed by the varying parameter. Polynomial surfaces have zero weight rates.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The value does not identify a single boundary side.</exception>
    /// <exception cref="ArithmeticException">The homogeneous partial exceeds the finite coordinate range.</exception>
    public HomogeneousBSplineCurve CreateHomogeneousCrossBoundaryDerivativeCurve(SurfaceBoundarySides side)
    {
        var (fixedU, degree, jets, points, origin) = GetBoundaryDerivativeControls(side);
        var controls = new HomogeneousPoint3d[jets.Length == 0 ? points.Length : jets.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            if (jets.Length == 0)
            {
                controls[i] = new(points[i].OffsetFrom(default), 0);
                continue;
            }
            var rate = jets[i].Derivative;
            var weight = rate.Weight.ToDouble();
            if (!double.IsFinite(weight))
                throw new ArithmeticException("A boundary weight derivative exceeds the finite range.");
            var position = new Vector3d(
                rate.X.Add(rate.Weight.Multiply(ScaledNumber.From(origin.X))).ToDouble(),
                rate.Y.Add(rate.Weight.Multiply(ScaledNumber.From(origin.Y))).ToDouble(),
                rate.Z.Add(rate.Weight.Multiply(ScaledNumber.From(origin.Z))).ToDouble());
            if (!position.IsFinite)
                throw new ArithmeticException("A boundary numerator derivative exceeds the finite range.");
            controls[i] = new(position, weight);
        }
        return new(degree, controls, fixedU ? KnotsV : KnotsU);
    }

    private (bool FixedU, int Degree, BoundaryJet[] Jets, Point3d[] Points, Point3d Origin)
        GetBoundaryDerivativeControls(SurfaceBoundarySides side)
    {
        var (fixedU, atStart) = side switch
        {
            SurfaceBoundarySides.MinimumU => (true, true),
            SurfaceBoundarySides.MaximumU => (true, false),
            SurfaceBoundarySides.MinimumV => (false, true),
            SurfaceBoundarySides.MaximumV => (false, false),
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };
        var fixedKnots = fixedU ? KnotsU : KnotsV;
        var (start, end) = fixedU ? DomainU : DomainV;
        var parameter = atStart ? start : end;
        var fixedDegree = fixedU ? DegreeU : DegreeV;
        var varyingDegree = fixedU ? DegreeV : DegreeU;
        var varyingCount = fixedU ? ControlPointCountV : ControlPointCountU;
        var fixedStride = fixedU ? ControlPointCountV : 1;
        var varyingStride = fixedU ? 1 : ControlPointCountV;
        var first = SplineBasis.FindSpan(fixedKnots, fixedDegree, parameter) - fixedDegree;

        var hasWeights = _weights.Length != 0;
        var origin = default(Point3d);
        if (hasWeights)
        {
            var bounds = new Bounds3d(_controlPoints[first * fixedStride]);
            for (var i = 0; i <= fixedDegree; i++)
                for (var j = 0; j < varyingCount; j++)
                    bounds = bounds.Include(_controlPoints[(first + i) * fixedStride + j * varyingStride]);
            origin = ChooseDerivativeOrigin(bounds);
        }

        var jets = hasWeights ? new BoundaryJet[varyingCount] : [];
        var result = hasWeights ? [] : new Point3d[varyingCount];
        var size = fixedDegree + 1;
        Span<SurfaceTaylorControl> controls = size <= 32 ? stackalloc SurfaceTaylorControl[size] : new SurfaceTaylorControl[size];
        Span<SurfaceTaylorControl> work = size <= 32 ? stackalloc SurfaceTaylorControl[size] : new SurfaceTaylorControl[size];
        for (var j = 0; j < varyingCount; j++)
        {
            for (var i = 0; i <= fixedDegree; i++)
            {
                var index = (first + i) * fixedStride + j * varyingStride;
                var coordinates = PositionOffset(_controlPoints[index], origin);
                var weight = ScaledNumber.From(hasWeights ? _weights[index] : 1);
                controls[i] = new(coordinates.X.Multiply(weight), coordinates.Y.Multiply(weight), coordinates.Z.Multiply(weight), weight);
            }

            var value = default(SurfaceTaylorControl);
            if (hasWeights)
            {
                controls.CopyTo(work);
                value = EvaluateDerivativePolygon(work, fixedKnots, first, fixedDegree, 0, parameter);
            }
            DifferentiateControls(controls, fixedDegree, 1, fixedKnots, first, fixedDegree, 1);
            var derivative = EvaluateDerivativePolygon(controls[..fixedDegree], fixedKnots, first, fixedDegree, 1, parameter);
            if (hasWeights)
                jets[j] = new(value, derivative);
            else
                result[j] = derivative.ToVector().AsPoint();
        }

        return (fixedU, varyingDegree, jets, result, origin);
    }

    private static BSplineCurve BuildRationalBoundaryDerivative(ReadOnlySpan<double> knots, int degree, BoundaryJet[] jets)
    {
        var (clampedKnots, clamped) = ClampBoundaryJets(knots, degree, jets);
        var targetDegree = checked(2 * degree);
        var (productKnots, sections) = SplineDegreeElevation.Prepare(clampedKnots, degree, targetDegree);
        var product = new SurfaceTaylorControl[productKnots.Length - targetDegree - 1];
        var bezier = new BoundaryJet[degree + 1];
        var carry = new BoundaryJet[degree + 1];
        var multiplied = new SurfaceTaylorControl[targetDegree + 1];
        foreach (var section in sections)
            SplineDegreeElevation.TransformSection<BoundaryJet, SurfaceTaylorControl>(
                clampedKnots.AsSpan(section.SourceStart, section.SourceLength),
                clamped.AsSpan(section.SourceStart, section.SourceLength - degree - 1),
                productKnots.AsSpan(section.TargetStart, section.TargetLength),
                product.AsSpan(section.TargetStart, section.TargetLength - targetDegree - 1),
                bezier, carry, multiplied, MultiplyBoundaryJet);
        return ProjectPositiveCurveControls(targetDegree, productKnots, product);
    }

    private static BSplineCurve ProjectPositiveCurveControls(int degree, ReadOnlySpan<double> knots,
        ReadOnlySpan<SurfaceTaylorControl> product)
    {
        var minimumExponent = long.MaxValue;
        var maximumExponent = long.MinValue;
        foreach (var control in product)
        {
            if (!(control.Weight.Significand > 0))
                throw new ArithmeticException("The derivative curve requires positive rational weights.");
            minimumExponent = Math.Min(minimumExponent, control.Weight.Exponent);
            maximumExponent = Math.Max(maximumExponent, control.Weight.Exponent);
        }

        var minShift = maximumExponent - 1023;
        var maxShift = minimumExponent + 1074;
        if (minShift > maxShift)
            throw new ArithmeticException("The derivative weights exceed the finite double-precision range.");
        // A common scale preserves the quotient. Bring the largest weight toward one
        // when an unscaled product would overflow or lose precision as a subnormal.
        var shift = minimumExponent >= -1022 && maximumExponent <= 1023
            ? 0 : Math.Clamp(maximumExponent, minShift, maxShift);

        var points = new Point3d[product.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < product.Length; i++)
        {
            var control = product[i];
            points[i] = control.Project(ScaledNumber.From(1).Divide(control.Weight)).ToVector().AsPoint();
            weights[i] = new ScaledNumber(control.Weight.Significand, control.Weight.Exponent - shift).ToDouble();
        }
        return BSplineCurve.CreateUnclamped(degree, points, knots, weights);
    }

    private static (double[] Knots, BoundaryJet[] Controls) ClampBoundaryJets(ReadOnlySpan<double> knots, int degree, BoundaryJet[] jets)
    {
        var start = knots[degree];
        var end = knots[jets.Length];
        if (knots[0] == start && knots[^1] == end)
            return (knots.ToArray(), jets);

        var firstSpan = SplineBasis.FindSpan(knots, degree, start);
        var lastSpan = SplineBasis.FindSpan(knots, degree, end);
        var first = firstSpan - degree;
        // Re-evaluate only the control tuples changed by clamping the active interval.
        var controls = jets.AsSpan(first, lastSpan - first + 1).ToArray();
        var clamped = new double[controls.Length + degree + 1];
        clamped.AsSpan(0, degree + 1).Fill(start);
        knots[(firstSpan + 1)..(lastSpan + 1)].CopyTo(clamped.AsSpan(degree + 1));
        clamped.AsSpan(controls.Length).Fill(end);
        var work = new BoundaryJet[degree + 1];
        for (var i = 0; i < controls.Length; i++)
        {
            var oldTuple = knots.Slice(first + i + 1, degree);
            if (oldTuple[0] >= start && oldTuple[^1] <= end)
                continue;
            var active = oldTuple[0] < start ? first : lastSpan - degree;
            jets.AsSpan(active, work.Length).CopyTo(work);
            controls[i] = SplineControlNet.Blossom<BoundaryJet>(knots, active, clamped.AsSpan(i + 1, degree), work);
        }
        return (clamped, controls);
    }

    private static SurfaceTaylorControl MultiplyBoundaryJet(ReadOnlySpan<BoundaryJet> jets, int targetDegree, int row,
        double spanStart, double spanEnd)
    {
        var degree = jets.Length - 1;
        Span<double> blend = jets.Length <= 64 ? stackalloc double[jets.Length] : new double[jets.Length];
        var first = SplineControlNet.FillProductWeights(degree, targetDegree - degree, row, blend, out var count);
        var result = default(SurfaceTaylorControl);
        for (var k = 0; k < count; k++)
        {
            var i = first + k;
            var j = row - i;
            var (a, da) = jets[i];
            var (b, db) = jets[j];
            var term = new SurfaceTaylorControl(
                ScaledNumber.DifferenceOfProducts(da.X, b.Weight, a.X, db.Weight),
                ScaledNumber.DifferenceOfProducts(da.Y, b.Weight, a.Y, db.Weight),
                ScaledNumber.DifferenceOfProducts(da.Z, b.Weight, a.Z, db.Weight),
                a.Weight.Multiply(b.Weight));
            result = result.Add(term.Scale(ScaledNumber.From(blend[k])));
        }
        return result;
    }

    private readonly record struct BoundaryJet(SurfaceTaylorControl Position, SurfaceTaylorControl Derivative)
        : ISplineControl<BoundaryJet>
    {
        public static BoundaryJet Blend(BoundaryJet left, BoundaryJet right, double fraction) =>
            new(SurfaceTaylorControl.Blend(left.Position, right.Position, fraction),
                SurfaceTaylorControl.Blend(left.Derivative, right.Derivative, fraction));

        public static BoundaryJet Blend(BoundaryJet left, BoundaryJet right, double parameter, double lower, double upper) =>
            new(SurfaceTaylorControl.Blend(left.Position, right.Position, parameter, lower, upper),
                SurfaceTaylorControl.Blend(left.Derivative, right.Derivative, parameter, lower, upper));
    }
}
