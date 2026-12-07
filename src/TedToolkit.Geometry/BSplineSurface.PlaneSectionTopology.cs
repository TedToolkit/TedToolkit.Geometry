using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class PlaneSectionSearch
    {
        private int PatchCountV => surface.DegreeV + 1;

        private readonly record struct PlaneCoefficient(double Value) : ISplineControl<PlaneCoefficient>
        {
            public static PlaneCoefficient Blend(PlaneCoefficient a, PlaneCoefficient b, double fraction) =>
                new(Math.FusedMultiplyAdd(fraction, b.Value, (1 - fraction) * a.Value));

            public static PlaneCoefficient Blend(PlaneCoefficient a, PlaneCoefficient b, double parameter, double lower, double upper) =>
                Blend(a, b, (parameter - lower) / (upper - lower));
        }

        private void Search(PlaneCell source, DropPatch patch, Bounds2d bounds, PlaneField field, bool coincident, int depth,
            PlaneCoefficient[]? inherited = null, bool squareRoot = false)
        {
            var data = inherited ?? ReadField(patch, field);
            var low = double.PositiveInfinity;
            var high = double.NegativeInfinity;
            foreach (var cell in data)
            {
                low = Math.Min(low, cell.Value);
                high = Math.Max(high, cell.Value);
            }
            var zero = 32 * DropRoundoff * Math.Max(Math.Abs(low), Math.Abs(high));
            var monotoneU = Monotone(data, true);
            var monotoneV = Monotone(data, false);
            if (low > zero || high < -zero)
            {
                if (!squareRoot && !monotoneU && !monotoneV && Math.Max(low, -high) <= tolerance / (8 * scale) &&
                    TryCritical(patch, bounds, field, out var contact))
                    AddPoint(source, contact);
                return;
            }

            // A sign-definite Bernstein patch has no interior crossing.
            // Zero boundary polynomials and corner roots still have to be reported.
            if (low >= 0 || high <= 0)
            {
                AddBoundarySites(source, bounds, data, zero, coincident, null);
                if (!squareRoot && !monotoneU && !monotoneV && TryCritical(patch, bounds, field, out var contact))
                    AddPoint(source, contact);
                return;
            }
            if (TryTraceProduct(source, patch, bounds, data, low, high, coincident))
                return;
            if (monotoneU || monotoneV)
            {
                AddBoundaryEdges(source, bounds, data, zero, coincident);
                TraceMonotone(source, bounds, data, zero, monotoneU, coincident);
                return;
            }
            if (TraceRepeatedQuadratic(source, patch, bounds, data, low, high, coincident, true) ||
                TraceRepeatedQuadratic(source, patch, bounds, data, low, high, coincident, false))
                return;

            if (ModelDiameter(patch) <= tolerance / (16 * scale))
            {
                var sites = new List<Point2d>();
                AddBoundarySites(source, bounds, data, zero, coincident, sites);
                if (!squareRoot && TryCritical(patch, bounds, field, out var contact))
                {
                    foreach (var site in sites)
                        if (!SameUv(site, contact))
                            AddSegment(source, t => InterpolateUv(site, contact, t), coincident);
                    if (sites.Count == 0)
                        AddPoint(source, contact);
                    return;
                }
                if (sites.Count is 1 or 2)
                {
                    if (sites.Count == 1)
                        AddPoint(source, sites[0]);
                    else
                        AddSegment(source, t => InterpolateUv(sites[0], sites[1], t), coincident);
                    return;
                }
                if (sites.Count == 0)
                    return;
            }

            var alongU = depth % 2 == 0;
            var range = alongU ? bounds.U : bounds.V;
            var middle = range.Min + range.Length / 2;
            if (depth == 96 || !(range.Min < middle && middle < range.Max))
                throw new ArithmeticException("A spline section's critical cell cannot be resolved.");
            var (leftPatch, rightPatch) = patch.Bisect(alongU);
            var (left, right) = BisectControlGrid(data, surface.DegreeU, surface.DegreeV, alongU);
            var first = new ParameterInterval(range.Min, middle);
            var second = new ParameterInterval(middle, range.Max);
            Search(source, leftPatch, alongU ? bounds.WithU(first) : bounds.WithV(first), field, coincident, depth + 1, left, squareRoot);
            Search(source, rightPatch, alongU ? bounds.WithU(second) : bounds.WithV(second), field, coincident, depth + 1, right, squareRoot);
        }

        private bool TryTraceProduct(PlaneCell source, DropPatch patch, Bounds2d bounds, PlaneCoefficient[] data,
            double low, double high, bool coincident)
        {
            var size = Math.Max(Math.Abs(low), Math.Abs(high));
            var pivot = Array.FindIndex(data, coefficient => Math.Abs(coefficient.Value) == size);
            var row = pivot / PatchCountV;
            var column = pivot % PatchCountV;
            var pivotValue = data[pivot].Value;
            var u = new double[surface.DegreeU + 1];
            var v = new double[PatchCountV];
            for (var i = 0; i < u.Length; i++)
                u[i] = data[i * PatchCountV + column].Value / pivotValue;
            for (var j = 0; j < v.Length; j++)
                v[j] = data[row * PatchCountV + j].Value / size;
            const double rounding = 64 * DropRoundoff;
            var controls = patch.Controls;
            for (var i = 0; i < u.Length; i++)
                for (var j = 0; j < v.Length; j++)
                {
                    var index = i * PatchCountV + j;
                    var actual = data[index].Value / size;
                    var difference = Math.Abs(Math.FusedMultiplyAdd(-u[i], v[j], actual));
                    var allowed = Math.Min(rounding, tolerance / (8 * scale) * controls[index].Weight / size);
                    if (difference > allowed)
                        return false;
                }

            AddLines(u, true);
            AddLines(v, false);
            return true;

            void AddLines(double[] coefficients, bool fixedU)
            {
                if (Math.Abs(coefficients[0]) <= rounding)
                    AddEdgeSegment(source, bounds, !fixedU, false, coincident);
                if (Math.Abs(coefficients[^1]) <= rounding)
                    AddEdgeSegment(source, bounds, !fixedU, true, coincident);
                foreach (var crossing in BSplineCurve.IsolateBernsteinRoots(coefficients, rounding))
                    AddSegment(source, t => fixedU ? ToSource(bounds, crossing, t) : ToSource(bounds, t, crossing), coincident);
            }
        }

        private bool TraceRepeatedQuadratic(PlaneCell source, DropPatch patch, Bounds2d bounds, PlaneCoefficient[] data,
            double low, double high, bool coincident, bool solveU)
        {
            if ((solveU ? surface.DegreeU : surface.DegreeV) != 2)
                return false;
            var across = solveU ? PatchCountV : surface.DegreeU + 1;
            var stride = solveU ? PatchCountV : 1;
            var size = Math.Max(Math.Abs(low), Math.Abs(high));
            var a = new Interval[across];
            var b = new Interval[across];
            var c = new Interval[across];
            var derivative = new PlaneCoefficient[data.Length];
            for (var i = 0; i < across; i++)
            {
                var start = solveU ? i : i * PatchCountV;
                var p = (Interval)data[start].Value / size;
                var q = (Interval)data[start + stride].Value / size;
                var r = (Interval)data[start + 2 * stride].Value / size;
                a[i] = p - 2 * q + r;
                b[i] = 2 * (q - p);
                c[i] = p;
                var d0 = data[start + stride].Value / size - data[start].Value / size;
                var d1 = data[start + 2 * stride].Value / size - data[start + stride].Value / size;
                derivative[start] = new(d0);
                derivative[start + stride] = new(.5 * (d0 + d1));
                derivative[start + 2 * stride] = new(d1);
            }
            var minimum = Math.Max(a.Min(coefficient => coefficient.Low), -a.Max(coefficient => coefficient.High));
            if (!(minimum > 0))
                return false;
            var square = RoundedBernstein.Product(b, b);
            var product = RoundedBernstein.Product(a, c);
            var margin = 0d;
            var magnitude = 0d;
            for (var i = 0; i < square.Length; i++)
            {
                var ac = 4 * product[i];
                magnitude = Math.Max(magnitude, Math.Max(square[i].Magnitude, ac.Magnitude));
                margin = Math.Max(margin, (square[i] - ac).Magnitude);
            }
            if (margin > 128 * DropRoundoff * magnitude)
                return false;
            var minWeight = double.PositiveInfinity;
            var maxWeight = 0d;
            foreach (var control in patch.Controls)
            {
                minWeight = Math.Min(minWeight, control.Weight);
                maxWeight = Math.Max(maxWeight, control.Weight);
            }
            // A numerically repeated root is interchangeable with the derivative
            // root only if the possible split is also below model tolerance.
            var maximumTravel = Math.Sqrt(margin) / minimum * 2 * ModelDiameter(patch) * (maxWeight / minWeight);
            if (!(maximumTravel * scale <= tolerance / 2))
                return false;
            TraceMonotone(source, bounds, derivative, 32 * DropRoundoff, solveU, coincident);
            return true;
        }

        private static PlaneCoefficient[] ReadField(DropPatch patch, PlaneField field)
        {
            var controls = patch.Controls;
            var result = new PlaneCoefficient[controls.Length];
            for (var i = 0; i < controls.Length; i++)
                result[i] = new(Math.FusedMultiplyAdd(-field.Offset, controls[i].Weight, controls[i].Numerator.Dot(field.Normal)));
            return result;
        }

        private bool Monotone(PlaneCoefficient[] data, bool axisU)
        {
            var count = axisU ? surface.DegreeU : surface.DegreeV;
            var across = axisU ? PatchCountV : surface.DegreeU + 1;
            var stride = axisU ? PatchCountV : 1;
            var positive = false;
            var negative = false;
            for (var i = 0; i < across; i++)
            {
                var start = axisU ? i : i * PatchCountV;
                for (var j = 0; j < count; j++)
                {
                    var a = data[start + j * stride].Value;
                    var b = data[start + (j + 1) * stride].Value;
                    positive |= b > a;
                    negative |= b < a;
                }
            }
            return positive != negative;
        }

        private void TraceMonotone(PlaneCell source, Bounds2d bounds, PlaneCoefficient[] data,
            double zero, bool solveU, bool coincident)
        {
            var first = ReadEdge(data, !solveU, false);
            var second = ReadEdge(data, !solveU, true);
            if (IsZeroEdge(first, zero) || IsZeroEdge(second, zero))
                return; // The monotone direction has at most one root per interior fiber.
            var cuts = new SortedSet<double> { 0, 1 };
            foreach (var root in BSplineCurve.IsolateBernsteinRoots(first, zero))
                cuts.Add(root);
            foreach (var root in BSplineCurve.IsolateBernsteinRoots(second, zero))
                cuts.Add(root);
            var sites = cuts.ToArray();
            var previousInside = false;
            for (var i = 0; i < sites.Length; i++)
            {
                var a = sites[i];
                var b = i + 1 < sites.Length ? sites[i + 1] : a;
                var inside = b > a && TryFiber(data, solveU, a + (b - a) / 2, zero, out _);
                if (inside)
                {
                    AddSegment(source, Read, coincident);

                    Point2d Read(double t)
                    {
                        // Ease the independent coordinate at a tangential edge crossing.
                        var s = Math.Sin(Math.PI * t / 2);
                        var parameter = t == 1 ? b : Math.FusedMultiplyAdd(b - a, s * s, a);
                        if (!TryFiber(data, solveU, parameter, zero, out var root))
                            throw new ArithmeticException("A retained spline section fiber has no root.");
                        return Point(parameter, root);
                    }
                }
                else if (!previousInside && TryFiber(data, solveU, a, zero, out var root))
                    AddPoint(source, Point(a, root));
                previousInside = inside;
            }

            Point2d Point(double t, double root) => solveU ? ToSource(bounds, root, t) : ToSource(bounds, t, root);
        }

        private bool TryFiber(PlaneCoefficient[] data, bool solveU, double t, double zero, out double root)
        {
            var solved = solveU ? surface.DegreeU + 1 : PatchCountV;
            var fixedSize = solveU ? PatchCountV : surface.DegreeU + 1;
            Span<double> values = solved <= 64 ? stackalloc double[solved] : new double[solved];
            Span<double> control = fixedSize <= 64 ? stackalloc double[fixedSize] : new double[fixedSize];
            Span<double> work = Math.Max(solved, fixedSize) <= 64
                ? stackalloc double[Math.Max(solved, fixedSize)] : new double[Math.Max(solved, fixedSize)];
            for (var i = 0; i < solved; i++)
            {
                for (var j = 0; j < control.Length; j++)
                    control[j] = data[(solveU ? i : j) * PatchCountV + (solveU ? j : i)].Value;
                values[i] = BSplineCurve.EvaluateBernstein(control, t, work);
            }
            if ((t == 0 || t == 1) && IsZeroEdge(values, zero))
            {
                // On an entire zero boundary fiber, use the first nonzero
                // transverse jet to select the limiting interior root.
                for (var order = 1; order < fixedSize; order++)
                {
                    for (var i = 0; i < solved; i++)
                    {
                        for (var j = 0; j < fixedSize; j++)
                            control[j] = data[(solveU ? i : j) * PatchCountV + (solveU ? j : i)].Value;
                        for (var k = 0; k < order; k++)
                            for (var j = 0; j < fixedSize - k - 1; j++)
                                control[j] = control[j + 1] - control[j];
                        values[i] = control[t == 0 ? 0 : fixedSize - order - 1];
                    }
                    if (!IsZeroEdge(values, zero))
                        break;
                }
            }
            var a = values[0];
            var b = values[^1];
            if (Math.Abs(a) <= zero)
            {
                root = 0;
                return true;
            }
            if (Math.Abs(b) <= zero)
            {
                root = 1;
                return true;
            }
            root = 0;
            if (Math.Sign(a) == Math.Sign(b))
                return false;
            var lo = 0d;
            var hi = 1d;
            for (var i = 0; i < 60; i++)
            {
                root = lo + (hi - lo) / 2;
                var value = BSplineCurve.EvaluateBernstein(values, root, work);
                if (value == 0 || root == lo || root == hi)
                    break;
                if (Math.Sign(a) == Math.Sign(value))
                    lo = root;
                else
                    hi = root;
            }
            return true;
        }

        private void AddBoundaryEdges(PlaneCell source, Bounds2d bounds, PlaneCoefficient[] data, double zero, bool coincident)
        {
            for (var edge = 0; edge < 4; edge++)
            {
                var alongU = edge < 2;
                var upper = edge % 2 != 0;
                if (IsZeroEdge(ReadEdge(data, alongU, upper), zero))
                    AddEdgeSegment(source, bounds, alongU, upper, coincident);
            }
        }

        private void AddBoundarySites(PlaneCell source, Bounds2d bounds, PlaneCoefficient[] data, double zero,
            bool coincident, List<Point2d>? sites)
        {
            for (var edge = 0; edge < 4; edge++)
            {
                var alongU = edge < 2;
                var upper = edge % 2 != 0;
                var fixedSide = upper ? 1 : 0;
                var coefficients = ReadEdge(data, alongU, upper);
                if (IsZeroEdge(coefficients, zero))
                {
                    AddEdgeSegment(source, bounds, alongU, upper, coincident);
                    continue;
                }
                if (Math.Abs(coefficients[0]) <= zero)
                    Append(0);
                if (Math.Abs(coefficients[^1]) <= zero)
                    Append(1);
                foreach (var parameter in BSplineCurve.IsolateBernsteinRoots(coefficients, zero))
                    Append(parameter);

                void Append(double parameter)
                {
                    var uv = alongU ? ToSource(bounds, parameter, fixedSide) : ToSource(bounds, fixedSide, parameter);
                    if (sites is null)
                        AddPoint(source, uv);
                    else if (sites.All(other => !SameUv(other, uv)))
                        sites.Add(uv);
                }
            }
        }

        private double[] ReadEdge(PlaneCoefficient[] data, bool alongU, bool upper)
        {
            var count = alongU ? surface.DegreeU + 1 : PatchCountV;
            var stride = alongU ? PatchCountV : 1;
            var start = upper ? alongU ? surface.DegreeV : surface.DegreeU * PatchCountV : 0;
            var edge = new double[count];
            for (var i = 0; i < count; i++)
                edge[i] = data[start + i * stride].Value;
            return edge;
        }

        private static bool IsZeroEdge(ReadOnlySpan<double> values, double zero)
        {
            foreach (var value in values)
                if (Math.Abs(value) > zero)
                    return false;
            return true;
        }

        private bool TryCritical(DropPatch patch, Bounds2d bounds, PlaneField field, out Point2d contact)
        {
            var (u, v) = (.5, .5);
            contact = default;
            for (var i = 0; i < 16; i++)
            {
                var jet = patch.Evaluate(u, v);
                var a = jet.UU.Dot(field.Normal);
                var b = jet.UV.Dot(field.Normal);
                var c = jet.VV.Dot(field.Normal);
                var s = Math.Max(Math.Abs(a), Math.Max(Math.Abs(b), Math.Abs(c)));
                if (!(s > 0))
                    return false;
                a /= s;
                b /= s;
                c /= s;
                var determinant = Math.FusedMultiplyAdd(a, c, -b * b);
                if (Math.Abs(determinant) < 16 * DropRoundoff)
                    return false;
                var du = jet.U.Dot(field.Normal) / s;
                var dv = jet.V.Dot(field.Normal) / s;
                var stepU = (b * dv - c * du) / determinant;
                var stepV = (b * du - a * dv) / determinant;
                if (double.Hypot(stepU, stepV) <= 64 * DropRoundoff &&
                    Math.Abs(jet.Point.Dot(field.Normal) - field.Offset) <= tolerance / (8 * scale))
                {
                    contact = ToSource(bounds, u, v);
                    return true;
                }
                u += stepU;
                v += stepV;
                if (!(u >= 0 && u <= 1 && v >= 0 && v <= 1))
                    return false;
            }
            return false;
        }

        private static double ModelDiameter(DropPatch patch)
        {
            var bounds = Bounds3d.Empty;
            foreach (var control in patch.Controls)
                bounds = bounds.Include(control.Point.AsPoint());
            return bounds.Max.OffsetFrom(bounds.Min).Length;
        }

        private static Point2d InterpolateUv(Point2d p, Point2d q, double t) =>
            t == 1 ? q : new(Math.FusedMultiplyAdd(t, q.X - p.X, p.X), Math.FusedMultiplyAdd(t, q.Y - p.Y, p.Y));
    }
}
