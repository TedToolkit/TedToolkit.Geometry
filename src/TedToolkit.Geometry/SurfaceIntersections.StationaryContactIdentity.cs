// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's intersect/adv_surface_intersector/contact_identity.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Jet = TedToolkit.Geometry.SurfaceCertification.GapSurfaceJet;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class StationaryContactSearch
    {
        private readonly Dictionary<SectionUvPair, ContactRoot?> _roots = [];

        // Null leaves the caller's existing geometric duplicate rule in effect.
        public bool? Compare(SectionUvPair firstSite, SectionUvPair secondSite)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (firstSite == secondSite)
                return true;
            if (GetRoot(firstSite) is not { } a || GetRoot(secondSite) is not { } b)
                return null;
            Span<Interval> hull = stackalloc Interval[4];
            Span<Interval> jacobian = stackalloc Interval[16];
            Span<Interval> contraction = stackalloc Interval[16];
            for (var iteration = 0; iteration <= 8; iteration++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (Contains(a.Unique, b.Enclosure) || Contains(b.Unique, a.Enclosure))
                    return true;
                if (!TryPosition(a.Enclosure, out var p) || !TryPosition(b.Enclosure, out var q))
                    return null;
                if (Separated(p.X, q.X) || Separated(p.Y, q.Y) || Separated(p.Z, q.Z))
                    return false;
                for (var axis = 0; axis < 4; axis++)
                    hull[axis] = a.Enclosure[axis].Hull(b.Enclosure[axis]);
                if (!TryDerivativeEnclosure(hull, jacobian))
                    return null;
                KrawczykRootSolver.GetContraction(a.Inverse, jacobian, 4, contraction);
                if (ContractsOnDomain(contraction))
                    return true;
                if (iteration == 8 || !Refine(a) || !Refine(b))
                    break;
            }
            return null;

            static bool Separated(Interval a, Interval b) => a.High < b.Low || b.High < a.Low;
        }

        private ContactRoot? GetRoot(SectionUvPair site)
        {
            if (!_roots.TryGetValue(site, out var root))
                _roots.Add(site, root = Certify(site));
            return root;
        }

        private ContactRoot? Certify(SectionUvPair site)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Span<double> middle = stackalloc double[4];
            Span<double> value = stackalloc double[4];
            Span<double> jacobian = stackalloc double[16];
            ReadCoordinates(site, middle);
            for (var axis = 0; axis < 4; axis++)
                if (!(_domain[axis].Min < middle[axis] && middle[axis] < _domain[axis].Max))
                    return null;
            if (!TryLinearize(middle, value, jacobian))
                return null;

            for (var i = 0; i < jacobian.Length; i++)
                jacobian[i] *= _domain[i % 4].Length;
            if (!new DenseMatrix(4, 4, jacobian).TryInvert(out var inverse))
                return null;
            var root = new ContactRoot(new double[16], new Interval[4], new Interval[4]);
            inverse.CopyTo(root.Inverse);
            for (var i = 0; i < root.Inverse.Length; i++)
                root.Inverse[i] *= _domain[i / 4].Length;
            return KrawczykRootSolver.TryCertify(middle, root.Inverse, TryValueEnclosure, TryDerivativeEnclosure,
                root.Enclosure, root.Unique, _domain) ? root : null;
        }

        private bool Refine(ContactRoot root)
        {
            Span<double> middle = stackalloc double[4];
            Span<Interval> at = stackalloc Interval[4];
            Span<Interval> values = stackalloc Interval[4];
            Span<Interval> jacobian = stackalloc Interval[16];
            Span<Interval> contraction = stackalloc Interval[16];
            Span<Interval> image = stackalloc Interval[4];
            for (var axis = 0; axis < 4; axis++)
            {
                var region = root.Enclosure[axis];
                middle[axis] = double.Lerp(region.Low, region.High, .5);
                at[axis] = middle[axis];
            }
            if (!Contains(root.Enclosure, at) || !TryValueEnclosure(at, values) || !TryDerivativeEnclosure(root.Enclosure, jacobian))
                return false;
            KrawczykRootSolver.GetContraction(root.Inverse, jacobian, 4, contraction);
            KrawczykRootSolver.ComputeImage(middle, root.Inverse, values, contraction, root.Enclosure, image);
            for (var axis = 0; axis < 4; axis++)
            {
                var prior = root.Enclosure[axis];
                image[axis] = new(Math.Max(prior.Low, image[axis].Low), Math.Min(prior.High, image[axis].High));
                if (!(double.IsFinite(image[axis].Low) && double.IsFinite(image[axis].High) && image[axis].Low <= image[axis].High))
                    return false;
            }
            image.CopyTo(root.Enclosure);
            return true;
        }

        private bool ContractsOnDomain(ReadOnlySpan<Interval> contraction)
        {
            for (var row = 0; row < 4; row++)
            {
                var norm = default(Interval);
                for (var column = 0; column < 4; column++)
                    norm += ((contraction[row * 4 + column] * _domain[column].Length) / _domain[row].Length).Magnitude;
                if (!(norm.High < 1))
                    return false;
            }
            return true;
        }

        private bool TryPosition(ReadOnlySpan<Interval> area, out RoundedVector3d point)
        {
            point = default;
            if (!TryReadEnclosures(area, 0, out var a, out var b))
                return false;
            point = (a.Position + b.Position) * .5;
            return point.IsFinite;
        }

        private bool TryValueEnclosure(ReadOnlySpan<Interval> area, Span<Interval> values)
        {
            if (!TryReadEnclosures(area, 1, out var a, out var b))
                return false;
            var d = a.Position - b.Position;
            var n = b.U.Cross(b.V);
            values[0] = d.Dot(b.U);
            values[1] = d.Dot(b.V);
            values[2] = a.U.Dot(n);
            values[3] = a.V.Dot(n);
            return true;
        }

        private bool TryDerivativeEnclosure(ReadOnlySpan<Interval> area, Span<Interval> jacobian)
        {
            if (!TryReadEnclosures(area, 2, out var a, out var b))
                return false;
            var d = a.Position - b.Position;
            var n = b.U.Cross(b.V);
            var ns = b.UU.Cross(b.V) + b.U.Cross(b.UV);
            var nt = b.UV.Cross(b.V) + b.U.Cross(b.VV);
            jacobian[0] = a.U.Dot(b.U);
            jacobian[1] = a.V.Dot(b.U);
            jacobian[2] = default(Interval) - b.U.Dot(b.U) + d.Dot(b.UU);
            jacobian[3] = default(Interval) - b.V.Dot(b.U) + d.Dot(b.UV);
            jacobian[4] = a.U.Dot(b.V);
            jacobian[5] = a.V.Dot(b.V);
            jacobian[6] = default(Interval) - b.U.Dot(b.V) + d.Dot(b.UV);
            jacobian[7] = default(Interval) - b.V.Dot(b.V) + d.Dot(b.VV);
            jacobian[8] = a.UU.Dot(n);
            jacobian[9] = a.UV.Dot(n);
            jacobian[10] = a.U.Dot(ns);
            jacobian[11] = a.U.Dot(nt);
            jacobian[12] = a.UV.Dot(n);
            jacobian[13] = a.VV.Dot(n);
            jacobian[14] = a.V.Dot(ns);
            jacobian[15] = a.V.Dot(nt);
            return true;
        }

        private bool TryReadEnclosures(ReadOnlySpan<Interval> area, int order, out Jet a, out Jet b)
        {
            a = b = default;
            for (var i = 0; i < 4; i++)
                if (!(_domain[i].Min <= area[i].Low && area[i].Low <= area[i].High && area[i].High <= _domain[i].Max))
                    return false;
            return SurfaceCertification.TryReadGapSurfaceJet(first, area[0], area[1], order, out a, useDifferenceNets: true) &&
                SurfaceCertification.TryReadGapSurfaceJet(second, area[2], area[3], order, out b, useDifferenceNets: true);
        }

        private static bool Contains(ReadOnlySpan<Interval> outer, ReadOnlySpan<Interval> inner)
        {
            for (var i = 0; i < outer.Length; i++)
                if (!(outer[i].Low <= inner[i].Low && inner[i].High <= outer[i].High))
                    return false;
            return true;
        }

        private sealed record ContactRoot(double[] Inverse, Interval[] Enclosure, Interval[] Unique);
    }
}
