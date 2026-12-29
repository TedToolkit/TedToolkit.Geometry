// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/kernel.rs::shell_volume_estimate and
// solidcore-kernel/src/eval/surface.rs::face_flux_resolved. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    // All shells use the same origin. Moving the body must not change how
    // much of the absolute face flux cancels on a translated cavity.
    private static Point3d ShellFluxCenter(BrepRecord record)
    {
        var bounds = Bounds3d.Empty;
        foreach (var vertex in record.Vertices)
            bounds = bounds.Include(new(vertex.Point.X, vertex.Point.Y, vertex.Point.Z));
        if (bounds.IsInitial)
            return new(double.NaN, double.NaN, double.NaN);
        return bounds.Midpoint;
    }

    // A resolved quadrature can retain the authored shell side. A weak,
    // opposite or unavailable estimate requires the volume enclosure.
    private static bool EstimateSupportsShell(Brep body, BrepShellId materialSide, Point3d center, bool cavity)
    {
        if (!center.IsFinite)
            return false;

        try
        {
            const int evaluationLimit = 1 << 22;
            long work = 0;
            var plans = new List<ShellFluxFace>();
            foreach (var side in body.GetShell(materialSide).Faces)
            {
                var face = body.GetFace(side.Face);
                var surface = face.NurbsForm;
                var uLines = InteriorLines(surface.KnotsU);
                var vLines = InteriorLines(surface.KnotsV);
                var baseV = face.ModeledDomain?.V.Min ?? surface.DomainV.Start;
                var uses = new List<ShellFluxTrim>();
                foreach (var loopId in face.Loops)
                {
                    var loop = body.GetLoop(loopId);
                    for (var i = 0; i < loop.TrimCount; i++)
                    {
                        var trim = loop.GetTrim(i);
                        var guide = trim.ParameterCurve;
                        var spline = BrepCurveGeometry.ToBoundedSpline(guide, new(guide.DomainStart, guide.DomainEnd), 0);
                        var box = Bounds2d.Empty;
                        foreach (var p in spline.ControlPoints)
                            box = box.Include(new(p.X, p.Y));
                        var spans = 0;
                        for (var k = 1; k < spline.Knots.Length; k++)
                            if (spline.Knots[k] > spline.Knots[k - 1])
                                spans++;
                        var crossed = CountInterior(uLines, box.U.Min, box.U.Max) +
                            CountInterior(vLines, box.V.Min, box.V.Max);
                        var pieces = Math.Max(32L, 4L * (spans + (long)crossed));
                        var panels = 4 + CountInterior(vLines, Math.Min(baseV, box.V.Min), Math.Max(baseV, box.V.Max));
                        work += pieces * panels * 4;
                        if (work > evaluationLimit)
                            return false;
                        uses.Add(new(guide, trim.IsReversed, (int)pieces));
                    }
                }
                if (uses.Count == 0)
                    return false;
                plans.Add(new(surface, baseV, vLines, side.IsReversed, uses));
            }

            double volume = 0, fluxSum = 0;
            foreach (var plan in plans)
            {
                // The kernel occurrence faces the material. Its opposite
                // gives the outward volume of the solid or the inward void.
                var flux = EstimateFaceFlux(plan, center);
                volume += plan.Reversed ? flux : -flux;
                fluxSum += Math.Abs(flux);
            }
            var signed = cavity ? -volume : volume;
            return double.IsFinite(signed) && signed > fluxSum / 16;
        }
        catch (Exception error) when (IsImportFailure(error))
        {
            return false;
        }
    }

    private static double[] InteriorLines(ReadOnlySpan<double> knots)
    {
        var lines = new List<double>();
        for (var i = 1; i < knots.Length - 1; i++)
            if (knots[i] > knots[i - 1] && knots[i] < knots[^1])
                lines.Add(knots[i]);
        return [.. lines];
    }

    private static int CountInterior(double[] lines, double start, double end)
    {
        if (end <= start)
            return 0;
        var first = Array.BinarySearch(lines, start);
        var last = Array.BinarySearch(lines, end);
        return (last >= 0 ? last : ~last) - (first >= 0 ? first + 1 : ~first);
    }

    private static double EstimateFaceFlux(ShellFluxFace face, Point3d center)
    {
        // Green's theorem integrates -G du, with G the vertical integral
        // of the flux density from the base of the patch to the trim.
        var flux = 0d;
        foreach (var use in face.Trims)
        {
            var curve = use.Guide;
            var start = use.Reversed ? curve.DomainEnd : curve.DomainStart;
            var end = use.Reversed ? curve.DomainStart : curve.DomainEnd;
            var before = curve.Evaluate(start);
            for (var i = 0; i < use.Pieces; i++)
            {
                var mid = At((i + .5) / use.Pieces);
                var after = At((i + 1d) / use.Pieces);
                flux -= VerticalFlux(face, center, mid.X, mid.Y) * (after.X - before.X);
                before = after;
            }

            Point3d At(double f) => curve.Evaluate(start * (1 - f) + end * f);
        }
        return flux;
    }

    private static double VerticalFlux(ShellFluxFace face, Point3d center, double u, double v)
    {
        var low = Math.Min(face.BaseV, v);
        var high = Math.Max(face.BaseV, v);
        var sum = 0d;
        var first = low;
        foreach (var line in face.Breaks)
        {
            if (line >= high)
                break;
            if (line > low)
                IntegrateTo(line);
        }
        IntegrateTo(high);
        return v < face.BaseV ? -sum : sum;

        void IntegrateTo(double until)
        {
            var count = high > low ? Math.Max(1, (int)Math.Ceiling(4 * (until - first) / (high - low))) : 1;
            var width = (until - first) / count;
            for (var panel = 0; panel < count; panel++)
            {
                var bottom = first + width * panel;
                foreach (var node in GaussLegendreRule.GetNodes(4))
                {
                    var station = bottom + .5 * width * (node.Location + 1);
                    var (p, du, dv) = face.Surface.EvaluateWithDerivatives(u, station);
                    sum += .5 * width * node.Weight * p.OffsetFrom(center).Scale(1d / 3).Dot(du.Cross(dv));
                }
            }
            first = until;
        }
    }

    private sealed record ShellFluxFace(BSplineSurface Surface, double BaseV, double[] Breaks, bool Reversed,
        List<ShellFluxTrim> Trims);
    private readonly record struct ShellFluxTrim(ICurve3d Guide, bool Reversed, int Pieces);
}
