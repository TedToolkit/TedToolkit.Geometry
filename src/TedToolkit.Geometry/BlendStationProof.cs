// Adapts gn_enclose and the implicit coefficient solve in SolidCore's blend/fillet_section/certificate.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed class BlendStationProof(BlendSupportPatch first, BlendSupportPatch second, int firstSign, int secondSign,
    bool varying)
{
    private const int Dimension = 4;

    internal readonly record struct Motion(IntervalTaylorVector Leader, IntervalTaylorVector Tangent,
        IntervalTaylor FirstRadius, IntervalTaylor SecondRadius);

    internal bool TryEnclose(Motion motion, ReadOnlySpan<Interval> point, ReadOnlySpan<Interval> seeds,
        Span<Interval> tube, Span<Interval> root, [NotNullWhen(true)] out VerifiedInverse? inverse,
        ReadOnlySpan<Interval> commonTube = default)
    {
        inverse = null;
        Span<Interval> jacobian = stackalloc Interval[16];
        Span<Interval> value = stackalloc Interval[4];
        if (!ReadJacobian(point, motion, jacobian) || !TryPrecondition(jacobian, out var preconditioner) ||
            !ReadValue(point, motion, value))
            return false;
        Span<Interval> correction = stackalloc Interval[4];
        Multiply(preconditioner, value, correction);
        var move = Magnitude(correction);
        var halfWidth = Math.Max(4 * move, 1e-11 * (1 + Magnitude(point)));
        for (var i = 0; i < seeds.Length; i++)
            halfWidth = Math.Max(halfWidth, 1.25 * (seeds[i] - point[i]).Magnitude);
        if (!double.IsFinite(halfWidth))
            return false;
        if (commonTube.IsEmpty)
        {
            for (var i = 0; i < Dimension; i++)
                tube[i] = Interval.Outward(point[i].Low - halfWidth, point[i].High + halfWidth);
        }
        else
            commonTube.CopyTo(tube);
        // On a C¹ support the offset map is continuous across a knot.
        // The hull of the cell Jacobians bounds its change along any
        // segment by integrating the derivative on each piece. The same
        // hull covers the Newton linearization from either side of a knot.
        if (!ReadJacobian(tube, motion, jacobian))
            return false;
        var contract = new VerifiedInverse(preconditioner, jacobian);
        if (!(contract.Norm < 1))
            return false;
        Span<Interval> delta = stackalloc Interval[4];
        var inward = double.PositiveInfinity;
        for (var i = 0; i < Dimension; i++)
        {
            delta[i] = tube[i] - point[i];
            inward = Math.Min(inward, Math.Min((point[i] - tube[i].Low).Low, ((Interval)tube[i].High - point[i]).Low));
            if (seeds.Length > 0 && (seeds[i].Low < tube[i].Low || seeds[i].High > tube[i].High))
                return false;
        }

        // A seed in the tube also stays there under Newton: for a root x*, the
        // next error is bounded by 2q/(1-q) times the previous error.
        Interval gap = 1 - (Interval)contract.Norm;
        var reach = (Interval)move / gap;
        var step = reach + (2 * (Interval)contract.Norm / gap) * (Magnitude(delta) + reach);
        if (seeds.Length > 0 && !(step.High < inward))
            return false;

        Span<Interval> image = stackalloc Interval[4];
        for (var i = 0; i < Dimension; i++)
            root[i] = tube[i];
        // Strict inclusion proves existence and uniqueness. Further iterations
        // retain all solutions for every station in the interval.
        for (var iteration = 0; iteration < 8; iteration++)
        {
            for (var i = 0; i < Dimension; i++)
                delta[i] = root[i] - point[i];
            for (var i = 0; i < Dimension; i++)
                image[i] = point[i] - correction[i] + contract.ApplyErrorRow(i, delta);
            for (var i = 0; i < Dimension; i++)
            {
                if (iteration == 0 && !(image[i].Low > tube[i].Low && image[i].High < tube[i].High))
                    return false;
                root[i] = new(Math.Max(root[i].Low, image[i].Low), Math.Min(root[i].High, image[i].High));
                if (!(root[i].Low <= root[i].High))
                    return false;
            }
        }
        if (!ReadJacobian(root, motion, jacobian))
            return false;
        inverse = new(preconditioner, jacobian);
        return inverse.Norm < 1;
    }

    internal bool TryReadSection(Motion motion, ReadOnlySpan<Interval> root, VerifiedInverse inverse, int order,
        out HomogeneousRoundSection section)
    {
        section = default;
        Span<IntervalTaylor> uv = stackalloc IntervalTaylor[4];
        if (!TryReadStationPath(motion, root, inverse, order + (varying ? 1 : 0), uv) ||
            !ReadContacts(uv, motion.FirstRadius, motion.SecondRadius, out var contactA, out var contactB))
            return false;
        var radiusA = contactA.Normal * (motion.FirstRadius * -firstSign);
        var radiusB = contactB.Normal * (motion.SecondRadius * -secondSign);
        if (varying)
            return HomogeneousRoundSection.TryCreateEnvelope(contactA.Center, contactA.Foot, contactB.Foot, radiusA, radiusB, out section);
        var half = (contactA.Normal * -firstSign + contactB.Normal * -secondSign) * .5;
        var w2 = half.SquaredLength();
        if (!(w2[0].Low > 0 && double.IsFinite(w2[0].High)))
            return false;
        var w = w2.Sqrt();
        var middle = contactA.Center * w + (radiusA + radiusB) / (w * 2);
        section = new(contactA.Foot, middle, contactB.Foot, w);
        return true;
    }

    internal bool TryReadChordSection(Motion motion, ReadOnlySpan<Interval> root, VerifiedInverse inverse, int order,
        Span<HomogeneousTaylorControl> section)
    {
        Span<IntervalTaylor> uv = stackalloc IntervalTaylor[4];
        if (!TryReadStationPath(motion, root, inverse, order, uv) ||
            !ReadContacts(uv, motion.FirstRadius, motion.SecondRadius, out var a, out var b))
            return false;
        // The two feet are the homogeneous row of the chord, each with unit weight.
        section[0] = new(a.Foot, (Interval)1);
        section[1] = new(b.Foot, (Interval)1);
        return true;
    }

    internal RoundedVector3d? ReadRailNormal(ReadOnlySpan<Interval> root, Interval section)
    {
        var index = section == (Interval)0 ? 0 : section == (Interval)1 ? 2 : -1;
        if (index < 0 || !(index == 0 ? first : second).TryRead(root[index], root[index + 1], out _, out var direction))
            return null;
        var normal = direction.Read(0);
        return new RoundedVector3d(normal.X, normal.Y, normal.Z);
    }

    internal bool TryReadStationRate(Motion motion, ReadOnlySpan<Interval> root, VerifiedInverse inverse, int axis,
        out Interval rate)
    {
        Span<IntervalTaylor> uv = stackalloc IntervalTaylor[Dimension];
        if (TryReadStationPath(motion, root, inverse, 1, uv))
        {
            rate = uv[axis][1];
            return rate.IsFinite;
        }

        rate = default;
        return false;
    }

    private bool TryReadStationPath(Motion motion, ReadOnlySpan<Interval> root, VerifiedInverse inverse, int order,
        Span<IntervalTaylor> uv)
    {
        for (var i = 0; i < Dimension; i++)
            uv[i] = root[i];
        Span<Interval> right = stackalloc Interval[4];
        Span<Interval> coefficient = stackalloc Interval[4];
        for (var k = 1; k <= order; k++)
        {
            if (!ReadContacts(uv, motion.FirstRadius, motion.SecondRadius, out var a, out var b))
                return false;
            var difference = (b.Center - a.Center).Read(k);
            right[0] = difference.X;
            right[1] = difference.Y;
            right[2] = difference.Z;
            right[3] = (motion.Leader - a.Center).Dot(motion.Tangent)[k];
            if (!inverse.TrySolve(right, coefficient))
                return false;
            for (var i = 0; i < Dimension; i++)
                uv[i][k] = coefficient[i];
        }
        return true;
    }

    internal bool TryReadEqualAreaWeight(Motion motion, ReadOnlySpan<Interval> root, EqualAreaRoundWeight equalArea,
        out Interval weight)
    {
        weight = default;
        ReadOnlySpan<IntervalTaylor> uv = [root[0], root[1], root[2], root[3]];
        if (!ReadContacts(uv, motion.FirstRadius, motion.SecondRadius, out var a, out var b) ||
            !equalArea.TryRead(a.Normal.Dot(b.Normal) * (firstSign * secondSign), 0, out var enclosure))
            return false;
        weight = enclosure[0];
        return weight.IsFinite;
    }

    internal bool TryReadHighOrderSection(Motion motion, ReadOnlySpan<Interval> root, VerifiedInverse inverse,
        int stationOrder, int contactOrder, HighOrderSectionBasis? basis, EqualAreaRoundWeight? equalArea,
        Span<HomogeneousTaylorControl> controls, bool pointJet = false)
    {
        Span<IntervalTaylor> path = stackalloc IntervalTaylor[4];
        if (!TryReadStationPath(motion, root, inverse, stationOrder, path))
            return false;
        IntervalTaylor weight = default;
        if (equalArea is not null &&
            (!ReadContacts(path, motion.FirstRadius, motion.SecondRadius, out var stationA, out var stationB) ||
             !equalArea.TryRead(stationA.Normal.Dot(stationB.Normal) * (firstSign * secondSign), stationOrder, out weight, pointJet)))
            return false;
        Span<IntervalTaylor> jacobian = stackalloc IntervalTaylor[16];
        if (!ReadJacobianSeries(first, path[0], path[1], motion.FirstRadius * firstSign, motion.Tangent, 0, jacobian) ||
            !ReadJacobianSeries(second, path[2], path[3], motion.SecondRadius * secondSign, motion.Tangent, 2, jacobian))
            return false;
        Span<IntervalRadiusSeries> uv = stackalloc IntervalRadiusSeries[4];
        for (var i = 0; i < Dimension; i++)
            uv[i] = IntervalRadiusSeries.FromStation(path[i]);
        var radiusA = IntervalRadiusSeries.FromStation(motion.FirstRadius * firstSign);
        var radiusB = IntervalRadiusSeries.FromStation(motion.SecondRadius * secondSign);
        radiusA[1] = radiusA[0];
        radiusB[1] = radiusB[0];
        Span<IntervalTaylor> rhs = stackalloc IntervalTaylor[4];
        Span<IntervalTaylor> coefficient = stackalloc IntervalTaylor[4];
        for (var k = 1; k < contactOrder; k++)
        {
            for (var i = 0; i < Dimension; i++)
                uv[i][k] = default;
            if (!first.TryReadSeries(uv[0], uv[1], out var a, out var n1) ||
                !second.TryReadSeries(uv[2], uv[3], out var b, out var n2))
                return false;
            var centerA = ReadRadiusCoefficient(a + n1 * radiusA, k);
            var delta = ReadRadiusCoefficient(b + n2 * radiusB, k) - centerA;
            rhs[0] = delta.X;
            rhs[1] = delta.Y;
            rhs[2] = delta.Z;
            rhs[3] = default(IntervalTaylor) - centerA.Dot(motion.Tangent);
            if (!TrySolveSeries(jacobian, inverse, rhs, stationOrder, coefficient))
                return false;
            for (var i = 0; i < Dimension; i++)
                uv[i][k] = coefficient[i];
        }

        for (var i = 0; i < Dimension; i++)
            uv[i][contactOrder] = default;
        if (!first.TryReadSeries(uv[0], uv[1], out var firstFoot, out var firstNormal) ||
            !second.TryReadSeries(uv[2], uv[3], out var secondFoot, out var secondNormal))
            return false;
        Span<IntervalTaylorVector> railA = stackalloc IntervalTaylorVector[contactOrder + 1];
        Span<IntervalTaylorVector> railB = stackalloc IntervalTaylorVector[contactOrder + 1];
        for (var k = 0; k <= contactOrder; k++)
        {
            railA[k] = ReadRadiusCoefficient(firstFoot, k);
            railB[k] = ReadRadiusCoefficient(secondFoot, k);
        }
        // The top derivative is intrinsic only in the normal direction.
        var normalA = ReadRadiusCoefficient(firstNormal, 0);
        var normalB = ReadRadiusCoefficient(secondNormal, 0);
        railA[^1] = normalA * railA[^1].Dot(normalA);
        railB[^1] = normalB * railB[^1].Dot(normalB);
        if (basis is null)
        {
            HighOrderSectionBasis.ReadVarying(weight, railA, railB, controls);
            return true;
        }
        for (var i = 0; i < controls.Length; i++)
        {
            var numerator = default(IntervalTaylorVector);
            for (var k = 0; k <= contactOrder; k++)
                numerator += railA[k] * basis.First[k][i] + railB[k] * basis.Second[k][i];
            controls[i] = new(numerator, basis.Weights[i]);
        }
        return true;
    }

    private static bool ReadJacobianSeries(BlendSupportPatch chart, IntervalTaylor u, IntervalTaylor v, IntervalTaylor offset,
        IntervalTaylorVector tangent, int column, Span<IntervalTaylor> jacobian)
    {
        var x = IntervalRadiusSeries.FromStation(u);
        var y = IntervalRadiusSeries.FromStation(v);
        var radius = IntervalRadiusSeries.FromStation(offset);
        x[1] = (Interval)1;
        if (!chart.TryReadSeries(x, y, out var a, out var na))
            return false;
        x[1] = default;
        y[1] = (Interval)1;
        if (!chart.TryReadSeries(x, y, out var b, out var nb))
            return false;
        var du = ReadRadiusCoefficient(a + na * radius, 1);
        var dv = ReadRadiusCoefficient(b + nb * radius, 1);
        var sign = column == 0 ? 1 : -1;
        jacobian[column] = du.X * sign;
        jacobian[column + 1] = dv.X * sign;
        jacobian[4 + column] = du.Y * sign;
        jacobian[5 + column] = dv.Y * sign;
        jacobian[8 + column] = du.Z * sign;
        jacobian[9 + column] = dv.Z * sign;
        jacobian[12 + column] = column == 0 ? du.Dot(tangent) : default;
        jacobian[13 + column] = column == 0 ? dv.Dot(tangent) : default;
        return true;
    }

    private static bool TrySolveSeries(ReadOnlySpan<IntervalTaylor> jacobian, VerifiedInverse inverse,
        ReadOnlySpan<IntervalTaylor> rhs, int order, Span<IntervalTaylor> coefficient)
    {
        Span<Interval> value = stackalloc Interval[4];
        Span<Interval> solved = stackalloc Interval[4];
        coefficient.Clear();
        // Differentiate J(s) * x(s) = rhs(s) through the requested leader order.
        for (var k = 0; k <= order; k++)
        {
            for (var i = 0; i < Dimension; i++)
            {
                var remainder = rhs[i][k];
                for (var j = 1; j <= k; j++)
                for (var column = 0; column < Dimension; column++)
                    remainder -= jacobian[i * Dimension + column][j] * coefficient[column][k - j];
                value[i] = remainder;
            }
            if (!inverse.TrySolve(value, solved))
                return false;
            for (var i = 0; i < Dimension; i++)
                coefficient[i][k] = solved[i];
        }
        return true;
    }

    private static IntervalTaylorVector ReadRadiusCoefficient(ContactSeriesVector<IntervalRadiusSeries> series, int order) =>
        new(series.X[order], series.Y[order], series.Z[order]);

    private bool ReadValue(ReadOnlySpan<Interval> uv, Motion motion, Span<Interval> output)
    {
        ReadOnlySpan<IntervalTaylor> point = [uv[0], uv[1], uv[2], uv[3]];
        if (!ReadContacts(point, motion.FirstRadius[0], motion.SecondRadius[0], out var a, out var b))
            return false;
        var v = (a.Center - b.Center).Read(0);
        output[0] = v.X;
        output[1] = v.Y;
        output[2] = v.Z;
        output[3] = (a.Center.Read(0) - motion.Leader.Read(0)).Dot(motion.Tangent.Read(0));
        return true;
    }

    private bool ReadJacobian(ReadOnlySpan<Interval> uv, Motion motion, Span<Interval> jacobian)
    {
        if (!first.Contains(uv[0], uv[1]) || !second.Contains(uv[2], uv[3]))
            return false;
        var tangent = motion.Tangent.Read(0);
        return ReadColumns(first, uv[0], uv[1], motion.FirstRadius[0] * firstSign, tangent, 0, jacobian) &&
            ReadColumns(second, uv[2], uv[3], motion.SecondRadius[0] * secondSign, tangent, 2, jacobian);
    }

    private static bool ReadColumns(BlendSupportPatch chart, Interval u, Interval v, Interval offset, Vector direction,
        int column, Span<Interval> jacobian)
    {
        IntervalTaylor x = u;
        IntervalTaylor y = v;
        x[1] = 1;
        if (!chart.TryRead(x, y, out var firstFoot, out var firstNormal))
            return false;
        x[1] = 0;
        y[1] = 1;
        if (!chart.TryRead(x, y, out var secondFoot, out var secondNormal))
            return false;
        var a = (firstFoot + firstNormal * offset).Read(1);
        var b = (secondFoot + secondNormal * offset).Read(1);
        var sign = column == 0 ? 1 : -1;
        jacobian[column] = sign * a.X;
        jacobian[column + 1] = sign * b.X;
        jacobian[4 + column] = sign * a.Y;
        jacobian[5 + column] = sign * b.Y;
        jacobian[8 + column] = sign * a.Z;
        jacobian[9 + column] = sign * b.Z;
        jacobian[12 + column] = column == 0 ? a.Dot(direction) : default;
        jacobian[13 + column] = column == 0 ? b.Dot(direction) : default;
        return true;
    }

    private bool ReadContacts(ReadOnlySpan<IntervalTaylor> uv, IntervalTaylor firstRadius, IntervalTaylor secondRadius,
        out Contact a, out Contact b)
    {
        a = b = default;
        if (!first.TryRead(uv[0], uv[1], out var p, out var na) || !second.TryRead(uv[2], uv[3], out var q, out var nb))
            return false;
        a = new(p, na, p + na * (firstRadius * firstSign));
        b = new(q, nb, q + nb * (secondRadius * secondSign));
        return true;
    }

    private readonly record struct Contact(IntervalTaylorVector Foot, IntervalTaylorVector Normal, IntervalTaylorVector Center);

    private static bool TryPrecondition(ReadOnlySpan<Interval> jacobian, [NotNullWhen(true)] out double[]? inverse)
    {
        inverse = null;
        var maximum = Magnitude(jacobian);
        if (!(maximum > 0 && double.IsFinite(maximum)))
            return false;
        Span<double> approximate = stackalloc double[16];
        for (var i = 0; i < approximate.Length; i++)
            approximate[i] = Vector.Middle(jacobian[i]) / maximum;
        if (LuFactorization.Create(approximate, 4, out var factors) != LinearSolveStatus.Success)
            return false;
        var values = new double[16];
        Span<double> rhs = stackalloc double[4];
        Span<double> solution = stackalloc double[4];
        rhs.Clear();
        for (var column = 0; column < Dimension; column++)
        {
            rhs[column] = 1;
            if (factors!.Solve(rhs, solution) != LinearSolveStatus.Success)
                return false;
            rhs[column] = 0;
            for (var row = 0; row < Dimension; row++)
                values[row * Dimension + column] = solution[row] / maximum;
        }
        inverse = values;
        return true;
    }

    private static double Magnitude(ReadOnlySpan<Interval> vector)
    {
        var maximum = 0d;
        foreach (var value in vector)
            maximum = Math.Max(maximum, value.Magnitude);
        return maximum;
    }

    private static void Multiply(ReadOnlySpan<double> matrix, ReadOnlySpan<Interval> vector, Span<Interval> product)
    {
        for (var row = 0; row < Dimension; row++)
        {
            product[row] = default;
            for (var column = 0; column < Dimension; column++)
                product[row] += matrix[row * Dimension + column] * vector[column];
        }
    }

    internal sealed class VerifiedInverse
    {
        private readonly double[] _inverse;
        private readonly Interval[] _error = new Interval[16];
        internal double Norm { get; }

        internal VerifiedInverse(double[] inverse, ReadOnlySpan<Interval> matrix)
        {
            _inverse = inverse;
            for (var i = 0; i < Dimension; i++)
            {
                Interval bound = default;
                for (var j = 0; j < Dimension; j++)
                {
                    Interval error = i == j ? 1 : 0;
                    for (var k = 0; k < Dimension; k++)
                        error -= inverse[i * Dimension + k] * matrix[k * Dimension + j];
                    _error[i * Dimension + j] = error;
                    bound += error.Magnitude;
                }
                Norm = Math.Max(Norm, bound.High);
            }
        }

        internal Interval ApplyErrorRow(int row, ReadOnlySpan<Interval> vector)
        {
            Interval value = default;
            for (var k = 0; k < Dimension; k++)
                value += _error[row * Dimension + k] * vector[k];
            return value;
        }

        internal bool TrySolve(ReadOnlySpan<Interval> rhs, Span<Interval> solution)
        {
            Span<Interval> preconditioned = stackalloc Interval[4];
            Multiply(_inverse, rhs, preconditioned);
            var bound = ((Interval)Magnitude(preconditioned) / (1 - (Interval)Norm)).High;
            if (!double.IsFinite(bound))
                return false;
            solution.Fill(new(-bound, bound));
            Span<Interval> next = stackalloc Interval[4];
            for (var iteration = 0; iteration < 8; iteration++)
            {
                for (var i = 0; i < Dimension; i++)
                    next[i] = preconditioned[i] + ApplyErrorRow(i, solution);
                next.CopyTo(solution);
            }
            return true;
        }
    }
}
