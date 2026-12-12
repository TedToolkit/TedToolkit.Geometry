// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular order-two, no-stop tangent_end_rib of a circular
// revolution against an extended affine end face.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal readonly record struct NativeCuspRegularEnd(BSplineCurve Cut, BSplineCurve RoundTrim,
        BSplineCurve CliffTrim, double Bound);

    // Both carriers are the prepared faces. In particular the revolution still
    // has its before-end sweep extension and the plane retains its original UVs.
    // The cut runs from the tangent boss rail to the transverse roof rail.
    internal static bool TryFitNativeCuspRegularEnd(BSplineSurface round, BSplineSurface cliff,
        Point3d tangentEnd, Point3d otherEnd, double approximationTolerance,
        CancellationToken cancellationToken, out NativeCuspRegularEnd result)
    {
        result = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (!AffineSurfaceChart.TryCreate(cliff, out var cliffChart) ||
            !ReadEnd(tangentEnd, out var start, out var sigma0) ||
            !ReadEnd(otherEnd, out var end, out var sigma1))
            return false;
        const double effectiveZeroSqrt = 1e-6;
        var roundDomain = round.ActiveSurfaceBounds;
        var sectionTolerance = effectiveZeroSqrt * Math.Max(1, roundDomain.Height);
        if (Math.Abs(sigma0 - roundDomain.V.Max) > sectionTolerance ||
            Math.Abs(sigma1 - roundDomain.V.Min) > sectionTolerance ||
            Math.Abs(end.Along - start.Along) <= effectiveZeroSqrt * Math.Max(1, Math.Abs(start.Along)))
            return false;
        var (_, along, _) = round.EvaluateWithDerivatives(start.Along, sigma0,
            SplineKnotSide.Right, SplineKnotSide.Left);
        if (!(along.Length > 1e-12) ||
            Math.Abs(along.Dot(cliffChart.Frame.ZAxis)) > effectiveZeroSqrt * along.Length)
            return false;

        var roundNet = new NativeCuspRibNet(round, pastKnots: true);
        var cliffNet = new NativeCuspRibNet(cliff, pastKnots: false);
        var width = sigma1 - sigma0;
        var system = new NativeCuspRibSystem(sigma0, width, roundNet.TryRead, cliffNet.TryRead,
            roundNet.TryReadAbout, cliffNet.TryReadAbout);
        var capDomain = cliff.ActiveSurfaceBounds;
        if (!TryFitNativeRegularTangentRib(round, cliff, sigma0, sigma1, sectionIsU: false,
                reverse: false, adaptive: false, start, end, approximationTolerance, Solve, Certify,
                cancellationToken, out var rib, out var bound) || bound is not { } proved)
            return false;

        result = new(rib.Spatial, rib.FilletUv, rib.EndUv, proved);
        return true;

        bool ReadEnd(Point3d point, out NativeTangentRibStation station, out double sigma)
        {
            station = default;
            sigma = 0;
            var capUv = cliffChart.ParametersOf(point);
            if (!cliff.ActiveSurfaceBounds.Contains(capUv) ||
                cliff.Evaluate(capUv.X, capUv.Y).OffsetFrom(point).Length > approximationTolerance)
                return false;
            var matches = round.SolvePoint(point, new(DistanceTolerance: approximationTolerance, SingleResult: true));
            if (matches is not [var foot] || foot.IsRange || foot.Distance > approximationTolerance)
                return false;
            var uv = foot.Parameters.Min;
            station = new(uv.X, capUv, point);
            sigma = uv.Y;
            return true;
        }

        NativeTangentRibStation? Solve(double section, double along, Point2d uv) =>
            SolveNativeRegularTangentRibPoint(round, cliff, sectionIsU: false, section, along, uv,
                start.Along, end.Along, settle: true, cancellationToken);

        double[]? SolveProof(double time, double[] guess) =>
            Solve(sigma0 + width * time, guess[0], new(guess[1], guess[2])) is { } station ? Values(station) : null;

        NativeTangentRibSpanBound Certify(double lo, NativeTangentRibStation a, double hi, NativeTangentRibStation b,
            NativeTangentRibCurves curves, bool first)
        {
            var ay = Values(a);
            var by = Values(b);
            var proof = first
                ? system.ReadGradedFirstBound(curves, ay, hi, by, approximationTolerance, SolveProof, capDomain,
                    roundNet.TryReadAbout, cliffNet.TryReadAbout, cancellationToken)
                : system.ReadSpanBound(curves, lo, ay, hi, by, approximationTolerance, SolveProof, capDomain,
                    cancellationToken);
            return new(proof.Kind switch
            {
                NativeCuspRibBoundKind.Within => NativeTangentRibSpanStatus.Within,
                NativeCuspRibBoundKind.Open => NativeTangentRibSpanStatus.Open,
                _ => NativeTangentRibSpanStatus.Outside,
            }, proof.Distance);
        }

        static double[] Values(NativeTangentRibStation station) =>
            [station.Along, station.EndUv.X, station.EndUv.Y];
    }
}
