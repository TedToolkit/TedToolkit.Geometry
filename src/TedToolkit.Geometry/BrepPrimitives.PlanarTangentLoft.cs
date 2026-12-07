// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/sweep/skin_planar_g1.rs and solidcore-ops/src/sweep.rs::loft_sheet_planar_g1.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a sewn loft sheet through two closed planar sections with one tangent end.</summary>
    /// <param name="first">The section at the beginning of the loft.</param>
    /// <param name="last">The section at the end of the loft.</param>
    /// <param name="tangentEnd">The rim where the tangent follows the connector between the section centers.</param>
    /// <param name="crown">The derivative adjustment, from −0.9 to 3.</param>
    /// <param name="faced">Whether to orient the sheet outward from the region between the sections.</param>
    /// <param name="modelTolerance">The finite positive distance for matching and sewing.</param>
    /// <param name="cancellationToken">Cancels profile matching, wall construction or portable trim preparation.</param>
    /// <returns>The uncapped sheet and its original curve indices in face order.</returns>
    /// <exception cref="ArgumentException">A section is invalid, the center connector is tangent to the rim plane, or the walls do not sew.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The constrained end, crown or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A chord, common denominator or wall could not be certified.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static LoftSheetResult CreatePlanarTangentLoftSheet(PlanarLoftSection first, PlanarLoftSection last, CurveEnd tangentEnd,
        double crown = 0, bool faced = true, double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(last);
        ArgumentNullException.ThrowIfNull(first.Loop);
        ArgumentNullException.ThrowIfNull(last.Loop);
        ValidateProfileLoftTolerance(modelTolerance);
        if (tangentEnd is not (CurveEnd.Start or CurveEnd.End))
            throw new ArgumentOutOfRangeException(nameof(tangentEnd));
        if (!(crown >= -.9 && crown <= 3))
            throw new ArgumentOutOfRangeException(nameof(crown));
        if (!first.Loop.IsClosed(modelTolerance) || !last.Loop.IsClosed(modelTolerance))
            throw new ArgumentException("Both sections must be closed at the model tolerance.");
        if (LoftSectionMatching.Match([first, last], MaxLoftCurves, cancellationToken) is not { } matched)
            throw new ArgumentException("The section correspondence exceeded the supported segment count.");
        var a = matched[0];
        var b = matched[1];
        if (a.Loop.Segments.Length != b.Loop.Segments.Length || a.Loop.Segments.IsEmpty ||
            !a.Loop.IsClosed(modelTolerance) || !b.Loop.IsClosed(modelTolerance))
            throw new ArgumentException("The matched sections must have the same number of closed wall spans.");

        var firstCenter = LoftSectionMatching.ReadPlanarLoftCenter(first.Loop, cancellationToken);
        var lastCenter = LoftSectionMatching.ReadPlanarLoftCenter(last.Loop, cancellationToken);
        var run = last.Plane.Origin.OffsetFrom(first.Plane.Origin).Add(CenterOffset(last.Plane, lastCenter)
            .Subtract(CenterOffset(first.Plane, firstCenter)));
        var normal = tangentEnd == CurveEnd.Start ? first.Plane.ZAxis : last.Plane.ZAxis;
        var connector = new RoundedVector3d(run);
        var transverse = new RoundedVector3d(normal);
        var height = transverse.Dot(connector);
        var lengthSquared = connector.LengthSquared();
        if (!run.IsFinite || !lengthSquared.IsFinite || !height.IsFinite ||
            MinimumMagnitude(height) <= CertifiedGeometry.Gamma(64) * run.Length)
            throw new ArgumentException("The section centers do not define a tangent transverse to the constrained rim.");

        var count = a.Loop.Segments.Length;
        var rims = new (BSplineCurve First, BSplineCurve Last)[count];
        var scale = 1d;
        for (var i = 0; i < rims.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var p = PlanarProfilePlacement.Lift(a.Loop.Segments[i], first.Plane);
            var q = PlanarProfilePlacement.Lift(b.Loop.Segments[i], last.Plane);
            var left = BrepCurveGeometry.ToBoundedSpline(p.Curve, p.Interval, modelTolerance / 8);
            var right = BrepCurveGeometry.ToBoundedSpline(q.Curve, q.Interval, modelTolerance / 8);
            rims[i] = BSplineSurface.ReadTangentSkinRims(left, right);
            scale = Math.Min(scale, ReadTangentSkinChordScale(rims[i], connector, transverse, height, lengthSquared, cancellationToken));
        }

        var derivative = run.Scale(scale * (1 + crown) / 3);
        var active = tangentEnd == CurveEnd.Start ? a.Loop : b.Loop;
        var flip = faced ? (height.Low > 0) == (active.GetSignedArea().Value > 0) : first.Loop.GetSignedArea().Value < 0;
        var sources = ImmutableArray.CreateBuilder<ImmutableArray<int>>(count);
        var sheets = new Brep[count];
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var surface = BSplineSurface.MakeTangentSkinPatch(rims[i].First, rims[i].Last, tangentEnd, derivative);
            sheets[i] = CreateSurfaceSheet(flip ? surface : surface.SwapUV(), tolerance: modelTolerance);
            sources.Add([.. a.SourceSegments[i].Concat(b.SourceSegments[i].Select(index => first.Loop.Segments.Length + index))
                .Distinct().Order()]);
        }

        var sewn = BrepStitcher.StitchAdvanced(sheets, modelTolerance, new(SplitEdgesAtVertices: false));
        if (sewn.Body.Faces.Length != count || sewn.RemainingLaminaEdgeCount != 2 * count)
            throw new ArgumentException("The corresponding walls did not sew together at the model tolerance.");
        return new(sewn.Body.MatchSewnTrimIntervals(0, cancellationToken, makePortable: true), sources.MoveToImmutable());

        static Vector3d CenterOffset(Frame3d frame, Point2d uv) => frame.XAxis.Scale(uv.X).Add(frame.YAxis.Scale(uv.Y));
    }

    internal static double ReadTangentSkinChordScale((BSplineCurve First, BSplineCurve Last) curves,
        RoundedVector3d run, RoundedVector3d normal, RoundedInterval height, RoundedInterval lengthSquared, CancellationToken token)
    {
        ParameterInterval unit = new(0, 1);
        if (!CertifiedCurveSegments.TryReadProfile(curves.First, unit, out var a) ||
            !CertifiedCurveSegments.TryReadProfile(curves.Last, unit, out var b) || a.Count != b.Count)
            throw new ArithmeticException("The matched profiles have no aligned positive Bezier spans.");
        var pending = new Stack<(RoundedSplineControl[] Net, int Depth)>();
        for (var i = 0; i < a.Count; i++)
        {
            var first = a[i];
            var last = b[i];
            var delta = new RoundedSplineControl[first.Length];
            for (var j = 0; j < delta.Length; j++)
                delta[j] = new(last[j].X - first[j].X, last[j].Y - first[j].Y, last[j].Z - first[j].Z, first[j].Weight);
            pending.Push((delta, 0));
        }

        var scale = 1d;
        while (pending.TryPop(out var item))
        {
            token.ThrowIfCancellationRequested();
            var (net, depth) = item;
            if (!RoundedSplineControl.TryMakeWeightsPositive(net))
                throw new ArithmeticException("The chord net has no positive rational denominator.");
            var delta = net[0].Project();
            var along = normal.Dot(delta) / height;
            var across = run.Cross(delta) / lengthSquared;
            for (var i = 1; i < net.Length; i++)
            {
                delta = net[i].Project();
                along = Hull(along, normal.Dot(delta) / height);
                var side = run.Cross(delta) / lengthSquared;
                across = new(Hull(across.X, side.X), Hull(across.Y, side.Y), Hull(across.Z, side.Z));
            }

            var lower = Math.Max(MinimumMagnitude(along), across.ScaledLength().Low);
            if (lower > 0 && double.IsFinite(lower))
                scale = Math.Min(scale, lower);
            else if (depth < 10)
            {
                var (left, right) = SplineControlNet.SplitBezier<RoundedSplineControl>(net, .5);
                pending.Push((right, depth + 1));
                pending.Push((left, depth + 1));
            }
            else
                throw new ArithmeticException("A matched chord could not be separated from zero.");
        }
        return scale;

        static RoundedInterval Hull(RoundedInterval x, RoundedInterval y) => new(Math.Min(x.Low, y.Low), Math.Max(x.High, y.High));
    }

    private static double MinimumMagnitude(RoundedInterval interval) => Math.Max(0, Math.Max(interval.Low, -interval.High));
}
