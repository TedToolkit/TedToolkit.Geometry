// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/distance_bound.rs::{pieces_about,Piece,euclid_box} for query/contact.rs.

using static TedToolkit.Geometry.CertifiedGeometry;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal IEnumerable<ContactPiece> ReadContactPieces(Bounds2d modeled, Point3d origin, Point3d? analyticOrigin, Action? poll = null)
    {
        var netSize = 0d;
        for (var i = 0; i < _controlPoints.Length; i++)
        {
            if ((i & 255) == 0)
                poll?.Invoke();
            var w = _weights.Length == 0 ? 1 : _weights[i];
            var point = _controlPoints[i];
            var weighted = new Vector3d(point.X * w, point.Y * w, point.Z * w);
            if (!(w > 0 && double.IsFinite(w)) || !weighted.IsFinite)
                throw new NotSupportedException("The contact search requires finite positive homogeneous controls.");
            netSize = Math.Max(netSize, Math.Max(weighted.MaximumMagnitude, w));
        }

        var formError = 0d;
        if (NeedsBezierInsertion(_knotsU, DegreeU) || NeedsBezierInsertion(_knotsV, DegreeV))
            formError += Gamma(16 * (DegreeU + DegreeV)) * netSize;
        if (analyticOrigin is { } placement)
            formError += Gamma(32) * (2 * netSize + placement.MaximumMagnitude);

        const double endpointSlack = 8 * 2.220446049250313e-16;
        foreach (var patch in DecomposeToBezierPatches())
        {
            poll?.Invoke();
            var (u, v) = (patch.ActiveSurfaceBounds.U, patch.ActiveSurfaceBounds.V);
            if (modeled.Max.X <= u.Min || modeled.Min.X >= u.Max || modeled.Max.Y <= v.Min || modeled.Min.Y >= v.Max)
                continue;
            var a0 = Math.Max(0, Math.Max(0, (modeled.Min.X - u.Min) / u.Length) - endpointSlack);
            var a1 = Math.Min(1, Math.Min(1, (modeled.Max.X - u.Min) / u.Length) + endpointSlack);
            var b0 = Math.Max(0, Math.Max(0, (modeled.Min.Y - v.Min) / v.Length) - endpointSlack);
            var b1 = Math.Min(1, Math.Min(1, (modeled.Max.Y - v.Min) / v.Length) + endpointSlack);

            var controls = new ContactControl[patch._controlPoints.Length];
            var error = 0d;
            for (var i = 0; i < controls.Length; i++)
            {
                var point = patch._controlPoints[i];
                var w = patch._weights.Length == 0 ? 1 : patch._weights[i];
                var x = point.X * w;
                var y = point.Y * w;
                var z = point.Z * w;
                var ox = origin.X * w;
                var oy = origin.Y * w;
                var oz = origin.Z * w;
                controls[i] = new(x - ox, y - oy, z - oz, w);
                error = Math.Max(error, Gamma(2) * (Math.Abs(x) + Math.Abs(ox)));
                error = Math.Max(error, Gamma(2) * (Math.Abs(y) + Math.Abs(oy)));
                error = Math.Max(error, Gamma(2) * (Math.Abs(z) + Math.Abs(oz)));
            }
            error += formError * (1 + origin.MaximumMagnitude) * (1 + Gamma(2));
            if ((a0, a1, b0, b1) != (0, 1, 0, 1))
            {
                error += Gamma(4 * (2 * (DegreeU + DegreeV) + 4)) * (Largest(controls) + error);
                if (a0 > 0)
                    controls = SplitContactControls(controls, DegreeU, DegreeV, alongU: true, a0).Right;
                if (a1 < 1)
                    controls = SplitContactControls(controls, DegreeU, DegreeV, alongU: true, (a1 - a0) / (1 - a0)).Left;
                if (b0 > 0)
                    controls = SplitContactControls(controls, DegreeU, DegreeV, alongU: false, b0).Right;
                if (b1 < 1)
                    controls = SplitContactControls(controls, DegreeU, DegreeV, alongU: false, (b1 - b0) / (1 - b0)).Left;
            }

            var domain = new Bounds2d(u.Min + a0 * u.Length, v.Min + b0 * v.Length,
                u.Min + a1 * u.Length, v.Min + b1 * v.Length);
            yield return new ContactPiece(controls, DegreeU, DegreeV, error, domain);
        }

        static bool NeedsBezierInsertion(double[] knots, int degree)
        {
            for (var i = 0; i < knots.Length;)
            {
                var start = i++;
                while (i < knots.Length && knots[i] == knots[start])
                    i++;
                if (knots[start] > knots[0] && knots[start] < knots[^1] && i - start < degree)
                    return true;
            }
            return false;
        }
    }

    internal sealed class ContactPiece
    {
        private readonly ContactControl[] _controls;
        private readonly Point3d[] _points;
        private readonly int _degreeU;
        private readonly int _degreeV;
        private readonly double _error;
        private readonly double _widen;
        private readonly double _magnitude;

        internal ContactPiece(ContactControl[] controls, int degreeU, int degreeV, double error, Bounds2d domain)
        {
            _controls = controls;
            _points = new Point3d[controls.Length];
            _degreeU = degreeU;
            _degreeV = degreeV;
            _error = error;
            Domain = domain;

            var box = Bounds3d.Empty;
            var weight = double.PositiveInfinity;
            var size = 0d;
            for (var i = 0; i < controls.Length; i++)
            {
                var q = controls[i];
                weight = Math.Min(weight, q.W);
                var point = new Point3d(q.X / q.W, q.Y / q.W, q.Z / q.W);
                if (!point.IsFinite)
                    throw new ArithmeticException("The contact patch has a nonfinite Euclidean control.");
                box = box.Include(point);
                size = Math.Max(size, point.MaximumMagnitude);
                _points[i] = point;
            }
            if (!(weight - error > 0))
                throw new NotSupportedException("The contact patch weights are not proved positive.");
            _widen = error * (1 + size) / (weight - error) + Gamma(2) * size;
            if (!double.IsFinite(_widen))
                throw new ArithmeticException("The contact patch box exceeds double precision.");
            _magnitude = size + _widen;
            Box = new Bounds3d(new(box.Min.X - _widen, box.Min.Y - _widen, box.Min.Z - _widen),
                new(box.Max.X + _widen, box.Max.Y + _widen, box.Max.Z + _widen));
        }

        internal Bounds2d Domain { get; }
        internal Point2d Midpoint => new(.5 * (Domain.Min.X + Domain.Max.X), .5 * (Domain.Min.Y + Domain.Max.Y));
        internal Bounds3d Box { get; }
        internal double Size => Box.Size.MaximumMagnitude;

        internal (double Min, double Max) ExtentAlong(Vector3d axis)
        {
            var norm = Math.Abs(axis.X) + Math.Abs(axis.Y) + Math.Abs(axis.Z);
            var min = double.PositiveInfinity;
            var max = double.NegativeInfinity;
            foreach (var point in _points)
            {
                var extent = point.X * axis.X + point.Y * axis.Y + point.Z * axis.Z;
                min = Math.Min(min, extent);
                max = Math.Max(max, extent);
            }
            var slack = _widen * norm + Gamma(3) * _magnitude * norm;
            return (min - slack, max + slack);
        }

        // surface/distance_bound.rs::hull_bound. ReadContactPieces has already
        // subtracted the query point from the homogeneous numerator. The mean
        // support separates a slanting patch sooner than its coordinate box can.
        internal double DistanceFloor()
        {
            var sum = default(Vector3d);
            var net = Bounds3d.Empty;
            foreach (var point in _points)
            {
                sum = sum.Add(point.OffsetFrom(default));
                net = net.Include(point);
            }

            var x = Gap(net.Min.X, net.Max.X);
            var y = Gap(net.Min.Y, net.Max.Y);
            var z = Gap(net.Min.Z, net.Max.Z);
            var box = Math.Sqrt(x * x + y * y + z * z) * (1 - Gamma(5));
            if (!double.IsFinite(box))
                throw new ArithmeticException("The contact patch distance exceeds double precision.");
            var length = Math.Sqrt(sum.LengthSquared);
            if (!(length > 0 && double.IsFinite(length)))
                return box;

            var unit = sum.Divide(length);
            var norm = Math.Sqrt(unit.LengthSquared) * (1 + Gamma(6));
            var least = double.PositiveInfinity;
            foreach (var point in _points)
                least = Math.Min(least, point.X * unit.X + point.Y * unit.Y + point.Z * unit.Z);
            var size = Math.Max(net.Min.MaximumMagnitude, net.Max.MaximumMagnitude);
            var slack = 2 * _widen * norm + Gamma(3) * size * 3 * norm;
            var support = (least - slack) / norm * (1 - Gamma(2));
            return double.IsFinite(support) ? Math.Max(box, support) : box;

            double Gap(double low, double high)
            {
                var gap = Math.Max(0, Math.Max(low - _widen, -(high + _widen)));
                return Math.Max(0, gap - Gamma(1) * (Math.Max(Math.Abs(low), Math.Abs(high)) + _widen));
            }
        }

        internal ContactPiece[] Quarters()
        {
            var error = _error + Gamma(2 * (_degreeU + _degreeV) + 4) * (Largest(_controls) + _error);
            var (left, right) = SplitContactControls(_controls, _degreeU, _degreeV, alongU: true, .5);
            var (lowerLeft, upperLeft) = SplitContactControls(left, _degreeU, _degreeV, alongU: false, .5);
            var (lowerRight, upperRight) = SplitContactControls(right, _degreeU, _degreeV, alongU: false, .5);
            var (min, max, mid) = (Domain.Min, Domain.Max, Midpoint);
            return
            [
                new(lowerLeft, _degreeU, _degreeV, error, new(min, mid)),
                new(upperLeft, _degreeU, _degreeV, error, new(min.X, mid.Y, mid.X, max.Y)),
                new(lowerRight, _degreeU, _degreeV, error, new(mid.X, min.Y, max.X, mid.Y)),
                new(upperRight, _degreeU, _degreeV, error, new(mid, max)),
            ];
        }
    }

    internal readonly record struct ContactControl(double X, double Y, double Z, double W)
    {
        internal static ContactControl Blend(ContactControl a, ContactControl b, double t) =>
            new((1 - t) * a.X + t * b.X, (1 - t) * a.Y + t * b.Y,
                (1 - t) * a.Z + t * b.Z, (1 - t) * a.W + t * b.W);
    }

    private static double Largest(ReadOnlySpan<ContactControl> controls)
    {
        var largest = 0d;
        foreach (var q in controls)
            largest = Math.Max(largest, Math.Max(Math.Max(Math.Abs(q.X), Math.Abs(q.Y)), Math.Max(Math.Abs(q.Z), Math.Abs(q.W))));
        return largest;
    }

    private static (ContactControl[] Left, ContactControl[] Right) SplitContactControls(ContactControl[] source,
        int degreeU, int degreeV, bool alongU, double t)
    {
        var countV = degreeV + 1;
        var degree = alongU ? degreeU : degreeV;
        var lines = alongU ? countV : degreeU + 1;
        var stride = alongU ? countV : 1;
        var left = new ContactControl[source.Length];
        var right = new ContactControl[source.Length];
        var work = new ContactControl[degree + 1];
        for (var i = 0; i < lines; i++)
        {
            var start = alongU ? i : i * countV;
            for (var j = 0; j <= degree; j++)
                work[j] = source[start + j * stride];
            left[start] = work[0];
            right[start + degree * stride] = work[degree];
            for (var row = 1; row <= degree; row++)
            {
                var last = degree - row;
                for (var j = 0; j <= last; j++)
                    work[j] = ContactControl.Blend(work[j], work[j + 1], t);
                left[start + row * stride] = work[0];
                right[start + last * stride] = work[last];
            }
        }
        return (left, right);
    }
}
