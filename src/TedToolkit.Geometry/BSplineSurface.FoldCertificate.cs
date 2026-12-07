// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline and extrusion fold certificates in surface/surface/fold_certificate.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal SurfaceFoldCertificate CertifyEndSpanFolds(Bounds2d natural, Bounds2d domain,
        CancellationToken cancellationToken, Vector3d? extrusion = null)
    {
        var factor = _weights.Length == 0 ? 2 : 4;
        if (factor * (long)Math.Max(DegreeU, DegreeV) > BernsteinSurfacePolynomial.MaximumDegree ||
            !UsableEndSpans(_knotsU, DegreeU, ActiveSurfaceBounds.U) || !UsableEndSpans(_knotsV, DegreeV, ActiveSurfaceBounds.V))
            return new(SurfaceFoldStatus.SplineForm, domain.Midpoint);
        try
        {
            return new FoldProofSearch(this, natural, domain, extrusion, cancellationToken).Run(factor);
        }
        catch (ArithmeticException)
        {
            return new(SurfaceFoldStatus.LimitReached, domain.Midpoint);
        }
    }

    internal static SurfaceFoldCertificate CertifyExtrudedEndSpans(BSplineCurve profile, Vector3d direction,
        Bounds2d natural, Bounds2d domain, CancellationToken cancellationToken)
    {
        var points = new Point3d[2 * profile.ControlPoints.Length];
        var weights = profile.Weights.IsEmpty ? [] : new double[points.Length];
        for (var i = 0; i < profile.ControlPoints.Length; i++)
        {
            points[2 * i] = points[2 * i + 1] = profile.ControlPoints[i];
            if (weights.Length != 0)
                weights[2 * i] = weights[2 * i + 1] = profile.Weights[i];
        }
        // Build the translated column in the interval net, where an offset smaller than a
        // world-coordinate ulp is still present in the mathematical extrusion.
        var spline = CreateUnclamped(profile.Degree, 1, points, profile.Knots, [0, 0, 1, 1], weights);
        var unit = new ParameterInterval(0, 1);
        var result = spline.CertifyEndSpanFolds(new(natural.U, unit), new(domain.U, unit), cancellationToken, direction);
        return result.Parameters is { } uv ? result with { Parameters = new(uv.X, domain.Midpoint.Y) } : result;
    }

    private static bool UsableEndSpans(ReadOnlySpan<double> knots, int degree, ParameterInterval domain)
    {
        var first = SplineBasis.FindSpan(knots, degree, domain.Min);
        var last = SplineBasis.FindSpan(knots, degree, domain.Max, SplineKnotSide.Left);
        return knots[first + 1] - knots[first] > 1e-12 && knots[last + 1] - knots[last] > 1e-12;
    }

    private sealed class FoldProofSearch(BSplineSurface source, Bounds2d natural, Bounds2d domain,
        Vector3d? extrusion, CancellationToken cancellationToken)
    {
        private const int Grid = 20;
        private const int MaximumSplits = 4;
        private const int MaximumPieces = 1 << 16;
        private readonly Dictionary<(int U, int V), FoldPatch> _patches = [];
        private readonly double[] _breaksU = ReadBreaks(source._knotsU, source.DegreeU, natural.U);
        private readonly double[] _breaksV = ReadBreaks(source._knotsV, source.DegreeV, natural.V);
        private int _remaining;

        internal SurfaceFoldCertificate Run(int factor)
        {
            var size = (factor / 2 * source.DegreeU + 1) * (factor / 2 * source.DegreeV + 1);
            _remaining = MaximumPieces * 256 / (size * size);
            var u = Cut(domain.U, _breaksU, Grid);
            var v = Cut(domain.V, _breaksV, extrusion is null ? Grid : 1);
            if ((long)u.Length * v.Length > MaximumPieces)
                return new(SurfaceFoldStatus.LimitReached, domain.Midpoint);

            var pending = new Stack<(Bounds2d Box, int Depth)>();
            foreach (var a in u)
                foreach (var b in v)
                {
                    var piece = new Bounds2d(a, b);
                    if (!piece.IsContainedBy(natural))
                        pending.Push((piece, 0));
                }
            while (pending.TryPop(out var next))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var last = next.Depth >= MaximumSplits;
                var reason = CheckPiece(next.Box, last);
                if (reason == SurfaceFoldStatus.Proved)
                    continue;
                if ((reason == SurfaceFoldStatus.LimitReached && _remaining < 0) || last ||
                    !Split(next.Box, next.Depth + 1, pending))
                    return new(reason, next.Box.Midpoint);
            }
            return SurfaceContinuationValidation.Proved;
        }

        private SurfaceFoldStatus CheckPiece(Bounds2d box, bool last)
        {
            var reason = ReadNormal(box, out var normal);
            if (reason != SurfaceFoldStatus.Proved)
                return reason;
            if (!SurfaceContinuationValidation.TryReadDirection(normal.AtMiddle(), out var direction))
                return SurfaceFoldStatus.NormalNotProved;
            var touches = box.TryIntersect(natural, out _);
            reason = CheckProjection(normal, direction, strict: !last || !touches, SurfaceFoldStatus.NormalNotProved);
            if (reason != SurfaceFoldStatus.Proved)
                return reason;
            if (touches)
            {
                var mirror = new Bounds2d(Mirror(box.U, natural.U), Mirror(box.V, natural.V));
                reason = CheckStrip(mirror, direction, SurfaceFoldStatus.TurnBackAcrossSide);
                if (reason != SurfaceFoldStatus.Proved)
                    return reason;
            }

            reason = CheckKnot(box, direction, alongU: true);
            return reason == SurfaceFoldStatus.Proved ? CheckKnot(box, direction, alongU: false) : reason;
        }

        private SurfaceFoldStatus CheckKnot(Bounds2d box, Vector3d direction, bool alongU)
        {
            var span = alongU ? box.U : box.V;
            var target = alongU ? domain.U : domain.V;
            var active = alongU ? source.ActiveSurfaceBounds.U : source.ActiveSurfaceBounds.V;
            var knots = alongU ? source._knotsU : source._knotsV;
            var degree = alongU ? source.DegreeU : source.DegreeV;
            foreach (var at in new[] { span.Min, span.Max })
            {
                if (!(target.Min < at && at < target.Max && active.Min < at && at < active.Max) ||
                    SplineBasis.ReadKnotMultiplicity(knots, at) < degree)
                    continue;
                var window = at == span.Min ? new ParameterInterval(Math.Max(target.Min, at - span.Length), at) :
                    new(at, Math.Min(target.Max, at + span.Length));
                var strip = alongU ? new Bounds2d(window, box.V) : new(box.U, window);
                var result = CheckStrip(strip, direction, SurfaceFoldStatus.TurnBackAcrossKnot);
                if (result != SurfaceFoldStatus.Proved)
                    return result;
            }
            return SurfaceFoldStatus.Proved;
        }

        private SurfaceFoldStatus CheckStrip(Bounds2d box, Vector3d direction, SurfaceFoldStatus failure)
        {
            if (!(box.Width > 0 && box.Height > 0))
                return failure;
            foreach (var u in Cut(box.U, _breaksU, 1))
                foreach (var v in Cut(box.V, _breaksV, 1))
                {
                    var status = ReadNormal(new(u, v), out var normal);
                    if (status != SurfaceFoldStatus.Proved)
                        return status;
                    status = CheckProjection(normal, direction, strict: false, failure);
                    if (status != SurfaceFoldStatus.Proved)
                        return status;
                }
            return SurfaceFoldStatus.Proved;
        }

        private static SurfaceFoldStatus CheckProjection(OffsetPolynomialVector normal, Vector3d direction,
            bool strict, SurfaceFoldStatus failure)
        {
            var projection = normal.Dot(direction);
            var range = projection.Bounds;
            if (!range.IsFinite)
                return SurfaceFoldStatus.LimitReached;
            return (strict ? range.Low > 0 : !projection.HasProvedNegativeCoefficient) ? SurfaceFoldStatus.Proved : failure;
        }

        private SurfaceFoldStatus ReadNormal(Bounds2d box, out OffsetPolynomialVector normal)
        {
            cancellationToken.ThrowIfCancellationRequested();
            normal = default;
            if (--_remaining < 0)
                return SurfaceFoldStatus.LimitReached;
            var u = SplineBasis.FindSpan(source._knotsU, source.DegreeU, box.Min.X);
            var v = SplineBasis.FindSpan(source._knotsV, source.DegreeV, box.Min.Y);
            if (!_patches.TryGetValue((u, v), out var patch))
                _patches[(u, v)] = patch = BuildPatch(u, v);
            if (patch.Weight is { } weight && !(weight.Restrict(patch.Box, box).Bounds.Low > 0))
                return SurfaceFoldStatus.WeightNotPositive;
            normal = patch.Normal.Restrict(patch.Box, box);
            return SurfaceFoldStatus.Proved;
        }

        private FoldPatch BuildPatch(int u, int v)
        {
            var box = new Bounds2d(source._knotsU[u], source._knotsV[v], source._knotsU[u + 1], source._knotsV[v + 1]);
            var origin = source._controlPoints[(u - source.DegreeU) * source._countV + v - source.DegreeV];
            var controls = ExtractSectionControls(source, box, u, v, origin, 1);
            if (extrusion is { } direction)
            {
                for (var i = 0; i < controls.Length; i += 2)
                {
                    var c = controls[i];
                    controls[i + 1] = new(c.X.TightAdd(c.Weight.TightMultiply(direction.X)),
                        c.Y.TightAdd(c.Weight.TightMultiply(direction.Y)), c.Z.TightAdd(c.Weight.TightMultiply(direction.Z)), c.Weight);
                }
            }
            // Differentiate the full span before restricting it, so a one-ulp-wide
            // cut keeps the derivatives of the original polynomial.
            var form = OffsetPolynomialPatch.Read(controls, source.DegreeU, source.DegreeV, source._weights.Length != 0);
            return new(box, form.ReadReducedNormal(), form.Weight);
        }

        private bool Split(Bounds2d box, int depth, Stack<(Bounds2d Box, int Depth)> pending)
        {
            var u = box.U.Evaluate(.5);
            var v = box.V.Evaluate(.5);
            var splitU = box.Min.X < u && u < box.Max.X;
            var splitV = extrusion is null && box.Min.Y < v && v < box.Max.Y;
            if (!splitU && !splitV)
                return false;
            ParameterInterval[] us = splitU ? [new(box.Min.X, u), new(u, box.Max.X)] : [box.U];
            ParameterInterval[] vs = splitV ? [new(box.Min.Y, v), new(v, box.Max.Y)] : [box.V];
            foreach (var row in us)
                foreach (var column in vs)
                    pending.Push((new(row, column), depth));
            return true;
        }

        private static ParameterInterval Mirror(ParameterInterval piece, ParameterInterval original)
        {
            if (piece.Max <= original.Min)
                return new(original.Min, Math.Min(original.Max, original.Min + piece.Length));
            if (piece.Min >= original.Max)
                return new(Math.Max(original.Min, original.Max - piece.Length), original.Max);
            return piece;
        }

        private static double[] ReadBreaks(double[] knots, int degree, ParameterInterval original) =>
            [.. knots.AsSpan(degree, knots.Length - 2 * degree).ToArray().Append(original.Min).Append(original.Max).Distinct().Order()];

        private static ParameterInterval[] Cut(ParameterInterval interval, double[] breaks, int divisions)
        {
            var active = breaks.Where(x => interval.Min < x && x < interval.Max);
            var points = Enumerable.Range(0, divisions + 1).Select(i => interval.Evaluate((double)i / divisions))
                .Concat(active).Distinct().Order().ToArray();
            var result = new ParameterInterval[points.Length - 1];
            for (var i = 0; i < result.Length; i++)
                result[i] = new(points[i], points[i + 1]);
            return result;
        }

        private readonly record struct FoldPatch(Bounds2d Box, OffsetPolynomialVector Normal, OffsetPolynomial? Weight);
    }
}
