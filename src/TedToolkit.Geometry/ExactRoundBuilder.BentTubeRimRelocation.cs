// Adapts the positive rational seam relocation in SolidCore's surface/spline_seam.rs.
// The two cyclic phases retain their original parameter speeds to the certified knot-rounding debit.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryBoundBentRimRelocation(BSplineSurface prior, BSplineSurface moved, double split,
        CancellationToken cancellationToken, out double bound)
    {
        bound = 0;
        var (oldStart, oldEnd) = prior.DomainU;
        var origin = prior.ControlPoints[0];
        if (!TryReadBentRimPatches(prior, origin, out var old) || !TryReadBentRimPatches(moved, origin, out var current) ||
            prior.DegreeU != moved.DegreeU || prior.DegreeV != moved.DegreeV ||
            !prior.KnotsV.SequenceEqual(moved.KnotsV) || moved.DomainU != (split, oldEnd + (split - oldStart)))
            return false;

        var degree = prior.DegreeU;
        var columns = prior.DegreeV + 1;
        var speed = 0d;
        var tail = new List<Patch>();
        var head = new List<Patch>();
        foreach (var cell in old)
        {
            cancellationToken.ThrowIfCancellationRequested();
            speed = Math.Max(speed, BoundSpeed(cell, degree, columns));
            if (cell.Hi <= split)
                head.Add(cell);
            else if (cell.Lo >= split)
                tail.Add(cell);
            else
            {
                var fraction = (Band.Point(split) - Band.Point(cell.Lo)) / (Band.Point(cell.Hi) - Band.Point(cell.Lo));
                if (!(0 < fraction.Lo && fraction.Hi < 1))
                    return false;
                var pieces = SplitPatch(cell, degree, columns, split, fraction);
                head.Add(pieces.Left);
                tail.Add(pieces.Right);
            }
        }
        if (head.Count == 0 || tail.Count == 0 || current.Count != tail.Count + head.Count ||
            current[tail.Count - 1].Hi != oldEnd || current[tail.Count].Lo != oldEnd)
            return false;

        var frameError = 0d;
        var phaseError = 0d;
        for (var index = 0; index < current.Count; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var target = current[index];
            var source = index < tail.Count ? tail[index] : head[index - tail.Count];
            var turn = index < tail.Count ? Band.Point(0) : Band.Point(oldEnd) - Band.Point(oldStart);
            // With the affine correspondence of each knot interval, the maximum deviation
            // from the intended t or t-1 phase is at one of its ends.
            var lo = (Band.Point(target.Lo) - turn - Band.Point(source.Lo)).Magnitude;
            var hi = (Band.Point(target.Hi) - turn - Band.Point(source.Hi)).Magnitude;
            phaseError = Math.Max(phaseError, Math.Max(lo, hi));
            frameError = Math.Max(frameError, BoundSameBasis(source.Net, target.Net));
        }
        var phaseDebit = Product(phaseError, speed);
        bound = Sum(frameError, phaseDebit);
        return double.IsFinite(bound);
    }

    private static bool TryReadBentRimPatches(BSplineSurface spline, Point3d origin, out List<Patch> patches)
    {
        patches = [];
        var p = spline.DegreeU;
        var q = spline.DegreeV;
        var knots = spline.KnotsU.ToArray();
        var runs = knots.GroupBy(u => u).ToArray();
        if (p < 1 || q < 1 || runs.Length < 2 || runs[0].Count() != p + 1 || runs[^1].Count() != p + 1 ||
            runs.Skip(1).SkipLast(1).Any(group => group.Count() != p) ||
            spline.ControlPointCountU != p * (runs.Length - 1) + 1 || spline.ControlPointCountV != q + 1 ||
            spline.KnotsV.Length != 2 * (q + 1) ||
            spline.KnotsV[..(q + 1)].ToArray().Any(knot => knot != spline.DomainV.Start) ||
            spline.KnotsV[(q + 1)..].ToArray().Any(knot => knot != spline.DomainV.End) ||
            spline.Weights.IsEmpty)
            return false;
        var controls = spline.ControlPoints;
        var weights = spline.Weights;
        for (var cell = 0; cell + 1 < runs.Length; cell++)
        {
            var net = new Pole[(p + 1) * (q + 1)];
            for (var i = 0; i < net.Length; i++)
            {
                var index = cell * p * (q + 1) + i;
                var point = controls[index];
                var w = Band.Point(weights[index]);
                if (!(w.Lo > 0 && double.IsFinite(w.Lo) && point.IsFinite))
                    return false;
                net[i] = new((Band.Point(point.X) - Band.Point(origin.X)) * w,
                    (Band.Point(point.Y) - Band.Point(origin.Y)) * w,
                    (Band.Point(point.Z) - Band.Point(origin.Z)) * w, w);
            }
            patches.Add(new(runs[cell].Key, runs[cell + 1].Key, net));
        }
        return true;
    }

    private static (Patch Left, Patch Right) SplitPatch(Patch patch, int degree, int columns, double split, Band alpha)
    {
        var a = new Pole[patch.Net.Length];
        var b = new Pole[patch.Net.Length];
        var work = patch.Net.ToArray();
        for (var col = 0; col < columns; col++)
        {
            a[col] = work[col];
            b[degree * columns + col] = work[degree * columns + col];
            for (var level = 1; level <= degree; level++)
            {
                var last = degree - level;
                for (var row = 0; row <= last; row++)
                {
                    var i = row * columns + col;
                    work[i] = work[i] * (Band.Point(1) - alpha) + work[i + columns] * alpha;
                }
                a[level * columns + col] = work[col];
                b[last * columns + col] = work[last * columns + col];
            }
        }
        return (new(patch.Lo, split, a), new(split, patch.Hi, b));
    }

    private static double BoundSameBasis(Pole[] a, Pole[] b)
    {
        var minimum = Math.Min(MinimumWeight(a), MinimumWeight(b));
        var radius = Quotient(a.Max(p => p.Norm), minimum);
        var dn = 0d;
        var dw = 0d;
        for (var i = 0; i < a.Length; i++)
        {
            var difference = b[i] - a[i];
            dn = Math.Max(dn, difference.Norm);
            dw = Math.Max(dw, difference.W.Magnitude);
        }
        return Quotient(Sum(dn, Product(dw, radius)), minimum);
    }

    private static double BoundSpeed(Patch patch, int degree, int columns)
    {
        var minimum = MinimumWeight(patch.Net);
        var radius = Quotient(patch.Net.Max(p => p.Norm), minimum);
        var dn = 0d;
        var dw = 0d;
        for (var i = 0; i + columns < patch.Net.Length; i++)
        {
            var difference = patch.Net[i + columns] - patch.Net[i];
            dn = Math.Max(dn, difference.Norm);
            dw = Math.Max(dw, difference.W.Magnitude);
        }
        var width = (Band.Point(patch.Hi) - Band.Point(patch.Lo)).Lo;
        return Product(Quotient(degree, width), Quotient(Sum(dn, Product(dw, radius)), minimum));
    }

    private static double MinimumWeight(Pole[] net) => net.Min(p => p.W.Lo);
    private static double Sum(double a, double b) => Math.BitIncrement(a + b);
    private static double Product(double a, double b) => Math.BitIncrement(a * b);
    private static double Quotient(double a, double b) => b > 0 ? Math.BitIncrement(a / b) : double.PositiveInfinity;
    private readonly record struct Patch(double Lo, double Hi, Pole[] Net);

    private readonly record struct Pole(Band X, Band Y, Band Z, Band W)
    {
        public double Norm => Math.BitIncrement(Math.Sqrt(
            Sum(Sum(Product(X.Magnitude, X.Magnitude), Product(Y.Magnitude, Y.Magnitude)), Product(Z.Magnitude, Z.Magnitude))));
        public static Pole operator +(Pole a, Pole b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
        public static Pole operator -(Pole a, Pole b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.W - b.W);
        public static Pole operator *(Pole a, Band b) => new(a.X * b, a.Y * b, a.Z * b, a.W * b);
    }

    private readonly record struct Band(double Lo, double Hi)
    {
        public double Magnitude => Math.Max(Math.Abs(Lo), Math.Abs(Hi));
        public static Band Point(double a) => new(a, a);
        public static Band operator +(Band a, Band b) => Out(a.Lo + b.Lo, a.Hi + b.Hi);
        public static Band operator -(Band a, Band b) => Out(a.Lo - b.Hi, a.Hi - b.Lo);
        public static Band operator /(Band a, Band b) => a * Out(1 / b.Hi, 1 / b.Lo);
        public static Band operator *(Band a, Band b)
        {
            var ll = a.Lo * b.Lo;
            var lh = a.Lo * b.Hi;
            var hl = a.Hi * b.Lo;
            var hh = a.Hi * b.Hi;
            return Out(Math.Min(Math.Min(ll, lh), Math.Min(hl, hh)), Math.Max(Math.Max(ll, lh), Math.Max(hl, hh)));
        }
        private static Band Out(double lo, double hi) => new(Math.BitDecrement(lo), Math.BitIncrement(hi));
    }
}
