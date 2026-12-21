// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvExtractCrvSeg, N_CrvElevateDegree and N_BezElevateDegree in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Extracts a clamped subcurve in the original parameterization.</summary>
    /// <param name="interval">A finite interval of positive width inside the active domain.</param>
    /// <returns>The subcurve taking each boundary value from inside the interval.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval is empty, degenerate, or outside the active domain.</exception>
    /// <exception cref="ArithmeticException">An exposed control is outside the finite coordinate range.</exception>
    public HomogeneousBSplineCurve Extract(ParameterInterval interval)
    {
        var start = interval.Min;
        var end = interval.Max;
        if (!(DomainStart <= start && start < end && end <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval), "The extraction requires a positive interval inside the active domain.");

        var result = start == DomainStart ? ClampEndpoint(atStart: true) : Split(start).Right;
        return end == DomainEnd ? result.ClampEndpoint(atStart: false) : result.Split(end).Left;
    }

    /// <summary>Affinely maps the active domain and exterior knots while retaining the homogeneous controls.</summary>
    /// <param name="domain">A new interval with finite positive width.</param>
    /// <returns>The reparameterized curve, or this instance when the domain is unchanged.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The new domain lacks finite positive width.</exception>
    /// <exception cref="ArithmeticException">The map would merge distinct knots or produce a nonfinite knot.</exception>
    public HomogeneousBSplineCurve Reparameterize(ParameterInterval domain)
    {
        if (!(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (domain.Min == DomainStart && domain.Max == DomainEnd)
            return this;
        var knots = new double[_knots.Length];
        SplineKnots.MapAffine(_knots, knots, DomainStart, DomainEnd, domain);
        SplineKnots.ValidateMappedKnots(_knots, knots);
        return new(Degree, _controls, knots);
    }

    /// <summary>Raises the degree while preserving the homogeneous spline in its active parameterization.</summary>
    /// <param name="targetDegree">The desired degree, at least the current degree.</param>
    /// <returns>The elevated curve, or this instance when the requested degree is already present.</returns>
    /// <remarks>
    /// A positive elevation clamps both active ends and adds the degree increment to each retained knot's
    /// multiplicity. An interior break keeps its independent left and right controls.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The target degree is too small or the resulting knots exceed array capacity.</exception>
    /// <exception cref="ArithmeticException">An elevated control is outside the finite coordinate range.</exception>
    public HomogeneousBSplineCurve ElevateDegree(int targetDegree)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(targetDegree, Degree);
        if (targetDegree == Degree)
            return this;

        var source = ClampEndpoint(atStart: true).ClampEndpoint(atStart: false);
        var (knots, sections) = SplineDegreeElevation.Prepare(source._knots, Degree, targetDegree);
        var points = new HomogeneousPoint3d[knots.Length - targetDegree - 1];
        var bezier = new ProjectiveControl[Degree + 1];
        var carry = new ProjectiveControl[Degree + 1];
        var elevated = new ProjectiveControl[targetDegree + 1];
        foreach (var section in sections)
        {
            var input = source._controls.AsSpan(section.SourceStart, section.SourceLength - Degree - 1);
            var output = points.AsSpan(section.TargetStart, section.TargetLength - targetDegree - 1);
            var inputKnots = source._knots.AsSpan(section.SourceStart, section.SourceLength);
            var outputKnots = knots.AsSpan(section.TargetStart, section.TargetLength);
            var normalized = new ProjectiveControl[input.Length];
            for (var i = 0; i < input.Length; i++)
                normalized[i] = ProjectiveControl.From(input[i]);
            var controls = new ProjectiveControl[output.Length];
            SplineDegreeElevation.ElevateSection<ProjectiveControl>(inputKnots, normalized, outputKnots, controls, bezier, carry, elevated);

            output[0] = input[0];
            output[^1] = input[^1];
            for (var i = 1; i < output.Length - 1; i++)
            {
                var copied = SplineDegreeElevation.FindCopiedControl(inputKnots, Degree, outputKnots, targetDegree, i);
                output[i] = copied >= 0 ? input[copied] : controls[i].ToPoint();
            }
        }
        return new(targetDegree, points, knots);
    }

    private HomogeneousBSplineCurve ClampEndpoint(bool atStart)
    {
        var parameter = atStart ? DomainStart : DomainEnd;
        if ((atStart ? _knots[0] : _knots[^1]) == parameter)
            return this;

        var (knots, first, count, firstInSpan, targetStart) = SplineKnots.PrepareEndpoint(_knots, Degree, parameter, atStart);
        var controls = _controls.AsSpan(first, count).ToArray();
        Span<ProjectiveControl> original = Degree < 32 ? stackalloc ProjectiveControl[Degree + 1] : new ProjectiveControl[Degree + 1];
        Span<ProjectiveControl> work = Degree < 32 ? stackalloc ProjectiveControl[Degree + 1] : new ProjectiveControl[Degree + 1];
        for (var i = 0; i < original.Length; i++)
            original[i] = ProjectiveControl.From(_controls[firstInSpan + i]);
        for (var target = targetStart; target < targetStart + Degree; target++)
        {
            original.CopyTo(work);
            controls[target] = SplineControlNet.Blossom(_knots, firstInSpan, knots.AsSpan(target + 1, Degree), work).ToPoint();
        }
        return new(Degree, controls, knots);
    }

    internal readonly record struct ProjectiveControl(ScaledNumber X, ScaledNumber Y, ScaledNumber Z, ScaledNumber Weight)
        : ISplineElevationControl<ProjectiveControl>
    {
        public static ProjectiveControl ElevationLerp(ProjectiveControl left, ProjectiveControl right, double fraction) =>
            left.Scale(ScaledNumber.From(1 - fraction)).Add(right.Scale(ScaledNumber.From(fraction)));

        public static ProjectiveControl ElevationAddScaled(ProjectiveControl sum, ProjectiveControl value, double weight) =>
            sum.Add(value.Scale(ScaledNumber.From(weight)));

        public static ProjectiveControl From(HomogeneousPoint3d point) =>
            new(ScaledNumber.From(point.Numerator.X), ScaledNumber.From(point.Numerator.Y),
                ScaledNumber.From(point.Numerator.Z), ScaledNumber.From(point.Weight));

        public HomogeneousPoint3d ToPoint()
        {
            var numerator = new Vector3d(X.ToDouble(), Y.ToDouble(), Z.ToDouble());
            var weight = Weight.ToDouble();
            if (!numerator.IsFinite || !double.IsFinite(weight))
                throw new ArithmeticException("The operation produced a nonfinite homogeneous control.");
            return new(numerator, weight);
        }

        public static ProjectiveControl Recover(ProjectiveControl point, ProjectiveControl neighbor, double width, double distance)
        {
            if (!(distance > 0))
                throw new ArithmeticException("The knot recovery interval has zero width.");
            var factor = ScaledNumber.From(width).Divide(ScaledNumber.From(distance));
            return neighbor.Add(point.Subtract(neighbor).Scale(factor));
        }

        public ProjectiveControl Add(ProjectiveControl other) =>
            new(X.Add(other.X), Y.Add(other.Y), Z.Add(other.Z), Weight.Add(other.Weight));

        public ProjectiveControl Subtract(ProjectiveControl other) =>
            new(X.Subtract(other.X), Y.Subtract(other.Y), Z.Subtract(other.Z), Weight.Subtract(other.Weight));

        public ProjectiveControl Scale(ScaledNumber factor) =>
            new(X.Multiply(factor), Y.Multiply(factor), Z.Multiply(factor), Weight.Multiply(factor));

        public ScaledNumber SquaredNorm() => SquaredSpatialNorm().Add(Weight.Multiply(Weight));

        public ScaledNumber SquaredSpatialNorm() => X.Multiply(X).Add(Y.Multiply(Y)).Add(Z.Multiply(Z));

        public static ProjectiveControl Blend(ProjectiveControl left, ProjectiveControl right, double fraction) =>
            Blend(left, right, fraction, 0, 1);

        public static ProjectiveControl Blend(ProjectiveControl left, ProjectiveControl right, double parameter, double lower, double upper)
        {
            if (parameter == lower || left == right)
                return left;
            if (parameter == upper)
                return right;

            var fromStart = parameter - lower;
            var fromEnd = upper - parameter;
            var a = ScaledNumber.From(fromEnd);
            var b = ScaledNumber.From(fromStart);
            var width = ScaledNumber.From(upper - lower);
            return new(BlendCoordinate(left.X, right.X), BlendCoordinate(left.Y, right.Y), BlendCoordinate(left.Z, right.Z),
                BlendCoordinate(left.Weight, right.Weight));

            ScaledNumber BlendCoordinate(ScaledNumber first, ScaledNumber second)
            {
                if (first == second)
                    return first;
                // Reconciliation can extrapolate. Use the nearer anchor in that case.
                if (fromStart < 0)
                    return first.Add(second.Subtract(first).Multiply(b).Divide(width));
                if (fromEnd < 0)
                    return second.Add(first.Subtract(second).Multiply(a).Divide(width));
                return first.Multiply(a).Add(second.Multiply(b)).Divide(width);
            }
        }
    }
}
