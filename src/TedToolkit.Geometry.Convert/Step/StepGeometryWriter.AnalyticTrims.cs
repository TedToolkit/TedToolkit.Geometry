// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts per-edge-use STEP chart sampling in step-export/src/brep_to_model.rs and lib.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private const int AnalyticTrimSegments = 64;

    private ulong AddSampledParameterCurve(ulong support, Point3d[] samples)
    {
        var knots = new double[samples.Length + 2];
        for (var i = 0; i < samples.Length; i++)
            knots[i + 1] = i;
        knots[^1] = samples.Length - 1;
        return AddParameterCurve(support, AddSplineCurve(1, samples, knots, [], planar: true));
    }

    private interface ISampledTrimChart
    {
        bool TrySample(HomogeneousBSplineCurve trim, out Point3d[] samples);
    }

    private sealed class AnalyticTrimChart(BSplineSurface form, ISurface3d support, FaceDomainRecord domain, double tolerance)
        : ISampledTrimChart
    {
        private readonly SurfaceBoundaryExtent.ExtentChart _chart = SurfaceBoundaryExtent.ExtentChart.FromSurface(support);
        private readonly Point2d _center = new(double.Lerp(domain.UStart, domain.UEnd, .5), double.Lerp(domain.VStart, domain.VEnd, .5));

        public bool TrySample(HomogeneousBSplineCurve trim, out Point3d[] samples)
        {
            samples = [];
            var center = form.Evaluate(_center.X, _center.Y);
            if (!_chart.TryProject(center, null, out var near))
                return false;

            var first = trim.Evaluate(trim.DomainStart);
            if (first.Z != 0)
                return false;
            // Lift a path from the interior of the authored patch to this particular boundary.
            // The two copies of a periodic seam then land one turn apart.
            for (var i = 1; i <= AnalyticTrimSegments; i++)
            {
                var fraction = i / (double)AnalyticTrimSegments;
                if (!Project(new(double.Lerp(_center.X, first.X, fraction), double.Lerp(_center.Y, first.Y, fraction)), near,
                        out var mapped, out _))
                    return false;
                near = mapped;
            }

            var output = new Point3d[AnalyticTrimSegments + 1];
            var atInitialPole = true;
            for (var i = 0; i < output.Length; i++)
            {
                var t = double.Lerp(trim.DomainStart, trim.DomainEnd, i / (double)AnalyticTrimSegments);
                var source = trim.Evaluate(t);
                if (source.Z != 0 || !Project(new(source.X, source.Y), near, out var mapped, out var pole))
                    return false;
                if (atInitialPole && !pole)
                {
                    // A longitude is undefined at the pole. Continue the adjacent meridian into it.
                    for (var j = 0; j < i; j++)
                        output[j] = new(mapped.X, output[j].Y, 0);
                    atInitialPole = false;
                }
                output[i] = new(mapped.X, mapped.Y, 0);
                near = mapped;
            }
            samples = output;
            return true;
        }

        private bool Project(Point2d source, Point2d near, out Point2d mapped, out bool pole)
        {
            var spatial = form.Evaluate(source.X, source.Y);
            pole = false;
            if (!_chart.TryProject(spatial, near, out mapped))
                return false;
            pole = (_chart.PoleAt(mapped, 0) & SurfaceSingularDirections.U) != 0;
            if (pole)
                mapped = new(near.X, mapped.Y);
            return support.Evaluate(mapped.X, mapped.Y).OffsetFrom(spatial).Length <= tolerance;
        }
    }

    private sealed partial class BrepOutput
    {
        private ulong? TryAddSampledTrim(ulong support, ISampledTrimChart chart, TrimRecord trim)
        {
            Point3d[] samples;
            try
            {
                if (!chart.TrySample(TrimSpline(trim).Spline, out samples))
                    return null;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return null;
            }
            return _geometry.AddSampledParameterCurve(support, samples);
        }
    }
}
