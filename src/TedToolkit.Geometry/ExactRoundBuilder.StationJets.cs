// Adapts the radius and leader series of SolidCore's blend/fillet_section/station.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct StationMotion(Vector3d LeaderRate, Vector3d TangentRate);

    private readonly record struct StationJets(Vector3d[] Derivatives, Vector3d[]? Rates, Vector3d NormalRate);

    private static bool TryRadiusJets(ReadOnlySpan<Vector3d> a, ReadOnlySpan<Vector3d> b, double firstOffset,
        double secondOffset, Vector3d tangent, int order, StationSystem system, StationMotion? motion,
        out StationJets firstJets, out StationJets secondJets)
    {
        firstJets = secondJets = default;
        var width = order + 1;
        Span<StationScalar> u1 = stackalloc StationScalar[width];
        Span<StationScalar> v1 = stackalloc StationScalar[width];
        Span<StationScalar> u2 = stackalloc StationScalar[width];
        Span<StationScalar> v2 = stackalloc StationScalar[width];
        u1.Clear();
        v1.Clear();
        u2.Clear();
        v2.Clear();
        Span<StationVector> first = stackalloc StationVector[width];
        Span<StationVector> second = stackalloc StationVector[width];
        Span<StationVector> n1 = stackalloc StationVector[width];
        Span<StationVector> n2 = stackalloc StationVector[width];
        Span<double> correction = stackalloc double[4];
        var moving = motion.HasValue;

        // Each missing Taylor coefficient enters the contact equation through the same Jacobian.
        // The rate of coefficient k depends on the value just solved at k and on earlier rates.
        for (var k = moving ? 0 : 1; k < order; k++)
        {
            if (k > 0)
            {
                if (!TryComposeFootAndNormal(a, u1, v1, k, moving, first, n1) ||
                    !TryComposeFootAndNormal(b, u2, v2, k, moving, second, n2))
                    return false;
                var c1 = ReadOffsetCoefficient(first, n1, k, firstOffset).Value;
                var c2 = ReadOffsetCoefficient(second, n2, k, secondOffset).Value;
                if (!system.TrySolve(c1.Subtract(c2), c1.Dot(tangent), correction))
                    return false;
                u1[k] = correction[0];
                v1[k] = correction[1];
                u2[k] = correction[2];
                v2[k] = correction[3];
            }
            if (motion is { } rate)
            {
                if (!TryComposeFootAndNormal(a, u1, v1, k, moving, first, n1) ||
                    !TryComposeFootAndNormal(b, u2, v2, k, moving, second, n2))
                    return false;
                var c1 = ReadOffsetCoefficient(first, n1, k, firstOffset);
                var c2 = ReadOffsetCoefficient(second, n2, k, secondOffset);
                var planeRate = k == 0
                    ? c1.Rate.Subtract(rate.LeaderRate).Dot(tangent) + system.First.Center.Dot(rate.TangentRate)
                    : c1.Rate.Dot(tangent) + c1.Value.Dot(rate.TangentRate);
                if (!system.TrySolve(c1.Rate.Subtract(c2.Rate), planeRate, correction))
                    return false;
                u1[k] = u1[k] with { Rate = correction[0] };
                v1[k] = v1[k] with { Rate = correction[1] };
                u2[k] = u2[k] with { Rate = correction[2] };
                v2[k] = v2[k] with { Rate = correction[3] };
            }
        }

        var normal1 = new StationVector(system.First.Normal, default);
        var normal2 = new StationVector(system.Second.Normal, default);
        if (moving)
        {
            if (!TryComposeFootAndNormal(a, u1, v1, 0, true, first, n1) ||
                !TryComposeFootAndNormal(b, u2, v2, 0, true, second, n2))
                return false;
            normal1 = n1[0];
            normal2 = n2[0];
        }
        ComposeFoot(a, u1, v1, order, moving, first, [], []);
        ComposeFoot(b, u2, v2, order, moving, second, [], []);
        return TryReadStationJets(first, normal1, order, moving, out firstJets) &&
            TryReadStationJets(second, normal2, order, moving, out secondJets);
    }

    private static StationVector ReadOffsetCoefficient(ReadOnlySpan<StationVector> foot,
        ReadOnlySpan<StationVector> normal, int index, double distance) =>
        foot[index] + (normal[index] + (index > 0 ? normal[index - 1] : default)) * distance;

    private static bool TryReadStationJets(Span<StationVector> foot, StationVector normal, int order, bool moving,
        out StationJets jets)
    {
        jets = default;
        // The highest coefficient is intrinsic only along the support normal, including its motion.
        foot[order] = normal * foot[order].Dot(normal);
        var values = new Vector3d[order];
        var rates = moving ? new Vector3d[order + 1] : null;
        if (rates is not null)
            rates[0] = foot[0].Rate;
        var factorial = 1d;
        for (var i = 1; i <= order; i++)
        {
            factorial *= i;
            var derivative = foot[i] * factorial;
            if (!derivative.IsFinite)
                return false;
            values[i - 1] = derivative.Value;
            if (rates is not null)
                rates[i] = derivative.Rate;
        }
        if (!foot[0].IsFinite)
            return false;
        jets = new(values, rates, normal.Rate);
        return true;
    }

    private static bool TryComposeFootAndNormal(ReadOnlySpan<Vector3d> partials, ReadOnlySpan<StationScalar> u,
        ReadOnlySpan<StationScalar> v, int order, bool moving, Span<StationVector> foot, Span<StationVector> normal)
    {
        Span<StationVector> tangentU = stackalloc StationVector[order + 1];
        Span<StationVector> tangentV = stackalloc StationVector[order + 1];
        ComposeFoot(partials, u, v, order, moving, foot, tangentU, tangentV);
        var scaleU = tangentU[0].Value.MaximumMagnitude;
        var scaleV = tangentV[0].Value.MaximumMagnitude;
        if (!(scaleU > 0 && scaleV > 0 && double.IsFinite(scaleU) && double.IsFinite(scaleV)))
            return false;
        for (var i = 0; i <= order; i++)
        {
            tangentU[i] /= scaleU;
            tangentV[i] /= scaleV;
        }

        Span<StationVector> cross = stackalloc StationVector[order + 1];
        for (var k = 0; k <= order; k++)
        {
            var sum = default(StationVector);
            for (var i = 0; i <= k; i++)
                sum += tangentU[i].Cross(tangentV[k - i]);
            cross[k] = sum;
        }
        var scale = cross[0].Value.MaximumMagnitude;
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;
        for (var i = 0; i <= order; i++)
            cross[i] /= scale;

        Span<StationScalar> length = stackalloc StationScalar[order + 1];
        length[0] = cross[0].Dot(cross[0]).Sqrt();
        normal[0] = cross[0] / length[0];
        if (!normal[0].IsFinite)
            return false;
        for (var k = 1; k <= order; k++)
        {
            // Read the next coefficients of L² = cross·cross and L N = cross.
            var squared = default(StationScalar);
            for (var i = 0; i <= k; i++)
                squared += cross[i].Dot(cross[k - i]);
            for (var i = 1; i < k; i++)
                squared -= length[i] * length[k - i];
            length[k] = squared / (2 * length[0]);
            var numerator = cross[k];
            for (var i = 1; i <= k; i++)
                numerator -= normal[k - i] * length[i];
            normal[k] = numerator / length[0];
            if (!normal[k].IsFinite)
                return false;
        }
        return true;
    }

    private static void ComposeFoot(ReadOnlySpan<Vector3d> partials, ReadOnlySpan<StationScalar> u, ReadOnlySpan<StationScalar> v,
        int order, bool moving, Span<StationVector> foot, Span<StationVector> tangentU, Span<StationVector> tangentV)
    {
        var width = order + 1;
        var degree = moving ? order + 1 : order;
        Span<StationScalar> powersU = stackalloc StationScalar[(degree + 1) * width];
        Span<StationScalar> powersV = stackalloc StationScalar[(degree + 1) * width];
        ReadStationPowers(u[..width], degree, powersU);
        ReadStationPowers(v[..width], degree, powersV);
        ReadOnlySpan<double> factorial = [1, 1, 2, 6, 24, 120];
        foot.Clear();
        tangentU.Clear();
        tangentV.Clear();
        var withTangents = !tangentU.IsEmpty;
        for (var i = 0; i <= degree; i++)
        for (var j = 0; j <= degree - i; j++)
        {
            var divisor = factorial[i] * factorial[j];
            var point = new StationVector(partials[StationIndex(i, j)].Divide(divisor), default);
            var du = withTangents ? new StationVector(partials[StationIndex(i + 1, j)].Divide(divisor), default) : default;
            var dv = withTangents ? new StationVector(partials[StationIndex(i, j + 1)].Divide(divisor), default) : default;
            for (var k = Math.Max(0, i + j - (moving ? 1 : 0)); k <= order; k++)
            {
                var coefficient = default(StationScalar);
                for (var l = 0; l <= k; l++)
                    coefficient += powersU[i * width + l] * powersV[j * width + k - l];
                foot[k] += point * coefficient;
                if (withTangents)
                {
                    tangentU[k] += du * coefficient;
                    tangentV[k] += dv * coefficient;
                }
            }
        }
    }

    private static void ReadStationPowers(ReadOnlySpan<StationScalar> arguments, int degree, Span<StationScalar> powers)
    {
        powers.Clear();
        powers[0] = 1;
        var width = arguments.Length;
        for (var p = 1; p <= degree; p++)
        for (var k = p - 1; k < width; k++)
        {
            var value = default(StationScalar);
            for (var l = 0; l <= k; l++)
                value += powers[(p - 1) * width + k - l] * arguments[l];
            powers[p * width + k] = value;
        }
    }

    private readonly record struct StationScalar(double Value, double Rate)
    {
        internal StationScalar Sqrt()
        {
            var root = Math.Sqrt(Value);
            return new(root, Rate / (2 * root));
        }

        public static implicit operator StationScalar(double value) => new(value, 0);
        public static StationScalar operator +(StationScalar a, StationScalar b) => new(a.Value + b.Value, a.Rate + b.Rate);
        public static StationScalar operator -(StationScalar a, StationScalar b) => new(a.Value - b.Value, a.Rate - b.Rate);
        public static StationScalar operator *(StationScalar a, StationScalar b) =>
            new(a.Value * b.Value, a.Rate * b.Value + a.Value * b.Rate);
        public static StationScalar operator /(StationScalar a, StationScalar b)
        {
            var value = a.Value / b.Value;
            return new(value, (a.Rate - value * b.Rate) / b.Value);
        }
    }

    private readonly record struct StationVector(Vector3d Value, Vector3d Rate)
    {
        internal bool IsFinite => Value.IsFinite && Rate.IsFinite;

        internal StationVector Cross(StationVector b) => new(Value.Cross(b.Value), Rate.Cross(b.Value).Add(Value.Cross(b.Rate)));

        internal StationScalar Dot(StationVector b) => new(Value.Dot(b.Value), Rate.Dot(b.Value) + Value.Dot(b.Rate));

        public static StationVector operator +(StationVector a, StationVector b) => new(a.Value.Add(b.Value), a.Rate.Add(b.Rate));
        public static StationVector operator -(StationVector a, StationVector b) => new(a.Value.Subtract(b.Value), a.Rate.Subtract(b.Rate));
        public static StationVector operator *(StationVector a, StationScalar b) =>
            new(a.Value.Scale(b.Value), a.Rate.Scale(b.Value).Add(a.Value.Scale(b.Rate)));
        public static StationVector operator /(StationVector a, StationScalar b)
        {
            var value = a.Value.Divide(b.Value);
            return new(value, a.Rate.Subtract(value.Scale(b.Rate)).Divide(b.Value));
        }
    }
}
