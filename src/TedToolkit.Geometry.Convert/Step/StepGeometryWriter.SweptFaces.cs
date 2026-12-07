// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts swept supports and STEP chart sampling in step-export/src/brep_to_model.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryWriter
{
    private sealed class SweptTrimChart(BSplineSurface form, ISurface3d support, Func<Point2d, Point2d> toAnalytic,
        StepSurfaceParameterMap toStep, double tolerance) : ISampledTrimChart
    {
        public bool TrySample(HomogeneousBSplineCurve trim, out Point3d[] samples)
        {
            samples = [];
            var output = new Point3d[AnalyticTrimSegments + 1];
            var bounds = form.ActiveSurfaceBounds;
            for (var i = 0; i < output.Length; i++)
            {
                var t = double.Lerp(trim.DomainStart, trim.DomainEnd, i / (double)AnalyticTrimSegments);
                var source = trim.Evaluate(t);
                if (source.Z != 0)
                    return false;
                var uv = new Point2d(source.X, source.Y);
                if (!bounds.Contains(uv))
                    return false;
                var analytic = toAnalytic(uv);
                var spatial = form.Evaluate(uv.X, uv.Y);
                if (!(support.Evaluate(analytic.X, analytic.Y).OffsetFrom(spatial).Length <= tolerance))
                    return false;
                var written = toStep.Map(analytic);
                output[i] = new(written.X, written.Y, 0);
            }
            samples = output;
            return true;
        }
    }

    private sealed partial class BrepOutput
    {
        private bool TryWriteSweptSupport(BSplineSurface form, SurfaceRecord? label, out WrittenFaceSupport result)
        {
            result = default;
            try
            {
                switch (label)
                {
                    case PlacedRevolutionSurfaceRecord record:
                    {
                        var support = (PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(record);
                        var expected = SurfaceSplineForm.Create(new RevolutionFaceLabel(support), ReadRevolutionDomain(form, support));
                        if (!MatchesSweepForm(form, expected.Spline, _distanceUncertainty))
                            return false;
                        var id = _geometry.AddSurface(support, out var map);
                        result = new(id, null, map.Determinant < 0,
                            new SweptTrimChart(form, support, expected.ToAnalyticParameters, map, _distanceUncertainty));
                        return true;
                    }
                    case LinearExtrusionSurfaceRecord { AnalyticDomain: { } domain } record:
                    {
                        var support = (LinearExtrusionSurface3d)SurfaceConverter.ToKernel(record);
                        var expected = support.ToMappedSplineForm(new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd),
                            record.SplineAxesSwapped);
                        if (!MatchesSweepForm(form, expected.Spline, _distanceUncertainty))
                            return false;
                        var id = _geometry.AddSurface(support, out var map);
                        result = new(id, null, record.SplineAxesSwapped ^ (map.Determinant < 0),
                            new SweptTrimChart(form, support, expected.ToAnalyticParameters, map, _distanceUncertainty));
                        return true;
                    }
                    default:
                        return false;
                }
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // A supplied label is optional. The authored spline carries the complete face.
                return false;
            }
        }

        private static Bounds2d ReadRevolutionDomain(BSplineSurface form, PlacedRevolutionSurface3d support)
        {
            var spline = form.ActiveSurfaceBounds;
            var along = support.ProfileParameterFirst ? spline.U : spline.V;
            var sweep = support.ProfileParameterFirst ? spline.V : spline.U;
            var angle = ReadArcDomain(sweep);
            if (support.Profile is Circle3d or Ellipse3d)
                along = ReadArcDomain(along);
            else if (support.Profile is LineSegment3d && (along.Min < support.ProfileDomain.Min || along.Max > support.ProfileDomain.Max))
                throw new NotSupportedException("The face extends beyond its bounded revolution generator.");
            return support.ProfileParameterFirst ? new(along, angle) : new(angle, along);

            static ParameterInterval ReadArcDomain(ParameterInterval axis) =>
                new(ConicSplineForm.AngleAtParameter(axis.Min), ConicSplineForm.AngleAtParameter(axis.Max));
        }

        private static bool MatchesSweepForm(BSplineSurface actual, BSplineSurface expected, double tolerance)
        {
            if (actual.DegreeU != expected.DegreeU || actual.DegreeV != expected.DegreeV ||
                !actual.KnotsU.SequenceEqual(expected.KnotsU) || !actual.KnotsV.SequenceEqual(expected.KnotsV))
                return false;
            var actualPoints = actual.ControlPoints;
            var expectedPoints = expected.ControlPoints;
            var actualWeights = actual.Weights;
            var expectedWeights = expected.Weights;
            for (var i = 0; i < actualPoints.Length; i++)
            {
                // Equal positive weights make the control distances an enclosure on every span.
                var a = actualWeights.IsEmpty ? 1d : actualWeights[i];
                var b = expectedWeights.IsEmpty ? 1d : expectedWeights[i];
                if (a != b || !(actualPoints[i].OffsetFrom(expectedPoints[i]).Length <= tolerance))
                    return false;
            }
            return true;
        }
    }
}
