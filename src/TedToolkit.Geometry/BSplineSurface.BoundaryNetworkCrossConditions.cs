// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts end_conditions and the derivative corrections in solidcore/src/nurbs/network.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static readonly double CrossedBoundaryLean = Math.Sin(.0175);
    private const double CrossedBoundaryCurvatureTolerance = .02;

    private sealed record CrossedBoundaryConditions(CrossedBoundaryAxisConditions? U, CrossedBoundaryAxisConditions? V);

    private sealed record CrossedBoundaryAxisConditions(bool AlongU, BoundaryNetworkEndCondition? Start,
        BoundaryNetworkEndCondition? End, int[] SectionOrder, int[] TransverseOrder, BSplineCurve[]? UnitStrengthTransversals);

    private sealed record CrossedBoundaryEnd(BSplineCurve Boundary, BSplineCurve? Neighbor, BSplineCurve[] Transversals,
        double[] Sites, double Gap, BoundaryNetworkEndCondition Condition, bool AlongU, bool AtStart, int SectionIndex,
        int[] TransverseOrder, double Size, BSplineCurve[]? UnitStrengthTransversals)
    {
        internal double EndSite => AtStart ? 0 : 1;
        internal SplineKnotSide EndSide => AtStart ? SplineKnotSide.Right : SplineKnotSide.Left;

        internal GordonNetworkException Refuse(GordonNetworkFailure reason, int? crossing = null,
            GordonBoundaryCrossingDiagnostic? boundaryCrossing = null, GordonBoundaryCurvatureDiagnostic? boundaryCurvature = null)
        {
            int? transverse = crossing is { } index ? TransverseOrder[index] : null;
            return new(reason, AlongU ? SectionIndex : transverse, AlongU ? transverse : SectionIndex)
            {
                BoundaryCrossing = boundaryCrossing,
                BoundaryCurvature = boundaryCurvature,
            };
        }
    }

    private readonly record struct CrossedBoundaryFieldFit(BoundaryLoftFields Residual, BoundaryLoftFields Corrections);
    private sealed record CrossedEndpointFit(CrossedBoundaryEnd End, CrossedBoundaryFieldFit Field);
    private sealed record CrossedAxisFit(BSplineSurface Patch, CrossedEndpointFit? Start, CrossedEndpointFit? End);

    private static bool HasBoundaryFaceCondition(ReadOnlySpan<BoundaryNetworkCurve> sources)
    {
        foreach (var source in sources)
            if (source.EndCondition is not null)
                return true;
        return false;
    }

    private static int? ReadBoundaryCurvatureIndex(ReadOnlySpan<BoundaryNetworkCurve> sources)
    {
        for (var i = 0; i < sources.Length; i++)
            if (sources[i].EndCondition is { Order: 2 })
                return i;
        return null;
    }

    private static CrossedBoundaryAxisConditions ReadCrossedBoundaryConditions(ReadOnlySpan<BoundaryNetworkCurve> sources,
        int[] sectionOrder, int[] transverseOrder, bool alongU)
    {
        for (var i = 1; i < sectionOrder.Length - 1; i++)
            if (sources[sectionOrder[i]].EndCondition is not null)
                throw BoundaryLoftRefusal(GordonNetworkFailure.ConditionPlacement, alongU, sectionOrder[i]);
        var first = sources[sectionOrder[0]].EndCondition;
        var last = sources[sectionOrder[^1]].EndCondition;
        var baseline = first is { Strength: not 1 } || last is { Strength: not 1 } ? new BSplineCurve[transverseOrder.Length] : null;
        return new(alongU, first, last, sectionOrder, transverseOrder, baseline);
    }

    private static BSplineSurface FitCrossedBoundaryConditions(BSplineSurface surface, BSplineCurve[] u, BSplineCurve[] v,
        CertifiedNetworkSites sites, CrossedBoundaryConditions conditions, double tolerance, CancellationToken cancellationToken)
    {
        var bounds = Bounds3d.Empty;
        foreach (var control in surface.ControlPoints)
            bounds = bounds.Include(control);
        var size = Math.Max(bounds.Size.Length, 1e-9);
        if (!double.IsFinite(size))
            throw new ArithmeticException("The boundary network size exceeds the finite range.");
        CheckCrossedCornerPlanes(u, v, sites, conditions, cancellationToken);
        var alongU = conditions.U is { } axisU ? FitCrossedAxis(surface, u, v, sites.U, sites.V, axisU, size, cancellationToken) : null;
        var alongV = conditions.V is { } axisV ? FitCrossedAxis(surface, v, u, sites.V, sites.U, axisV, size, cancellationToken) : null;
        var correction = alongU is not null && alongV is not null
            ? CombineCrossedCornerCorrections(alongU, alongV, sites, size, tolerance, cancellationToken)
            : (alongU ?? alongV)!.Patch;
        var zeroSurface = new BSplineSurface(1, 1, [default, default, default, default], [0, 0, 1, 1], [0, 0, 1, 1]);
        var fit = CombinePolynomialSurfaceBlends(surface, correction, zeroSurface, knotTolerance: 0);
        CrossedBoundaryEnd? stronger = null;
        Verify(alongU?.Start);
        Verify(alongU?.End);
        Verify(alongV?.Start);
        Verify(alongV?.End);
        if (stronger is not null && fit.CheckOffsetRegularity(0, cancellationToken: cancellationToken).Status != SurfaceOffsetRegularity.Regular)
            throw stronger.Refuse(GordonNetworkFailure.StrengthRegularity);
        return fit;

        void Verify(CrossedEndpointFit? endpoint)
        {
            if (endpoint is null)
                return;
            VerifyCrossedEnd(fit, endpoint.End, endpoint.Field.Corrections, cancellationToken);
            if (endpoint.End.Condition.Strength > 1)
                stronger ??= endpoint.End;
        }
    }

    private static void CheckCrossedCornerPlanes(BSplineCurve[] u, BSplineCurve[] v, CertifiedNetworkSites sites,
        CrossedBoundaryConditions conditions, CancellationToken cancellationToken)
    {
        if (conditions.U is not { } axisU || conditions.V is not { } axisV)
            return;

        for (var endU = 0; endU < 2; endU++)
        {
            var conditionU = endU == 0 ? axisU.Start : axisU.End;
            if (conditionU is null)
                continue;
            var i = endU == 0 ? 0 : u.Length - 1;
            for (var endV = 0; endV < 2; endV++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var conditionV = endV == 0 ? axisV.Start : axisV.End;
                if (conditionV is null)
                    continue;
                var j = endV == 0 ? 0 : v.Length - 1;
                // The existing endpoint checks handle frames this preflight could not evaluate.
                if (!TryReadNormal(u[i], sites.U[j], conditionU, out var normalU) ||
                    !TryReadNormal(v[j], sites.V[i], conditionV, out var normalV))
                    return;
                var sine = Math.Clamp(normalU.Cross(normalV).Length, 0, 1);
                if (sine > CrossedBoundaryLean)
                    throw new GordonNetworkException(GordonNetworkFailure.BoundaryTangency, axisU.SectionOrder[i], axisV.SectionOrder[j])
                    {
                        BoundaryCreaseAngleDegrees = double.RadiansToDegrees(Math.Asin(sine)),
                    };
            }
        }

        static bool TryReadNormal(BSplineCurve curve, double parameter, BoundaryNetworkEndCondition condition, out Vector3d normal)
        {
            normal = default;
            try
            {
                var jet = curve.EvaluateJet(parameter, parameter < 1 ? SplineKnotSide.Right : SplineKnotSide.Left);
                if (!condition.Faces.TryEvaluateFrame(jet.Position, jet.FirstDerivative, out var frame))
                    return false;
                normal = frame.Normal;
                return normal.IsFinite;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException)
            {
                return false;
            }
        }
    }

    private static CrossedAxisFit FitCrossedAxis(BSplineSurface surface, BSplineCurve[] sections, BSplineCurve[] transversals,
        double[] along, double[] across, CrossedBoundaryAxisConditions conditions, double size, CancellationToken cancellationToken)
    {
        var start = conditions.Start is { } first ? FitEnd(first, atStart: true) : null;
        var end = conditions.End is { } last ? FitEnd(last, atStart: false) : null;
        var patch = FitPolynomialBoundaryLoft(ZeroBoundarySections(sections.Length), across, start?.Field.Residual, end?.Field.Residual,
            conditions.AlongU, cancellationToken);
        return new(patch, start, end);

        CrossedEndpointFit FitEnd(BoundaryNetworkEndCondition condition, bool atStart)
        {
            var input = new CrossedBoundaryEnd(atStart ? sections[0] : sections[^1], atStart ? sections[1] : sections[^2],
                transversals, along, atStart ? across[1] - across[0] : across[^1] - across[^2], condition, conditions.AlongU, atStart,
                atStart ? conditions.SectionOrder[0] : conditions.SectionOrder[^1], conditions.TransverseOrder, size,
                conditions.UnitStrengthTransversals);
            return new(input, FitCrossedBoundaryResidual(surface, input, cancellationToken));
        }
    }

    private static BSplineCurve[] ZeroBoundarySections(int count)
    {
        var sections = new BSplineCurve[count];
        Array.Fill(sections, new BSplineCurve(1, [default, default], [0, 0, 1, 1]));
        return sections;
    }

    private static CrossedBoundaryFieldFit FitCrossedBoundaryResidual(BSplineSurface surface, CrossedBoundaryEnd end,
        CancellationToken cancellationToken)
    {
        var corrections = ReadCrossedDerivativeCorrections(end, cancellationToken);
        var stations = new SortedSet<double>(end.Sites) { 0, 1 };
        for (var i = 1; i < BoundaryFieldFitSteps; i++)
        {
            var t = i / (double)BoundaryFieldFitSteps;
            if (Array.TrueForAll(end.Sites, site => Math.Abs(site - t) > MinimumNetworkParameterGap))
                stations.Add(t);
        }
        var parameters = stations.ToArray();
        var tangent = new Point3d[parameters.Length];
        var curvature = corrections.Second is null ? null : new Point3d[parameters.Length];
        for (var i = 0; i < parameters.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = parameters[i];
            var wanted = ReadCrossedBoundaryTarget(end, t, corrections, out _);
            var actual = ReadCrossedSurfaceDerivatives(surface, end, t);
            tangent[i] = wanted.First.Subtract(actual.First).AsPoint();
            if (curvature is not null)
                curvature[i] = wanted.Second.Subtract(actual.Second).AsPoint();
        }
        return new(new(FitNetworkSamples(tangent, parameters, end.AlongU, end.SectionIndex, crossTangent: true),
            curvature is null ? null : FitNetworkSamples(curvature, parameters, end.AlongU, end.SectionIndex, crossTangent: true)), corrections);
    }

    private static BoundaryLoftFields ReadCrossedDerivativeCorrections(CrossedBoundaryEnd end, CancellationToken cancellationToken)
    {
        var first = new Point3d[end.Sites.Length];
        var second = end.Condition.Order == 2 ? new Point3d[first.Length] : null;
        for (var i = 0; i < first.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var natural = ReadCrossedBoundaryNatural(end, end.Sites[i], out var frame);
            var crossing = end.Transversals[i].EvaluateJet(end.EndSite, end.EndSide);
            if (!HasCrossedTangent(crossing.FirstDerivative, frame, end.AtStart))
                throw end.Refuse(GordonNetworkFailure.BoundaryTangency, i, DescribeCrossedTangentFailure(crossing.FirstDerivative, frame, end));
            first[i] = InBoundaryFrame(crossing.FirstDerivative.Subtract(natural), frame);
            if (second is not null)
            {
                var atOne = end.UnitStrengthTransversals is { } baseline ? baseline[i].EvaluateJet(end.EndSite, end.EndSide) : crossing;
                var onFace = ReadBoundaryCurvature(crossing.FirstDerivative, frame);
                if (!HasCrossedCurvature(atOne.FirstDerivative, atOne.SecondDerivative, crossing.FirstDerivative, onFace,
                        frame, end.Size, out var observed, out var expected))
                {
                    var family = end.AlongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
                    GordonBoundaryCurvatureDiagnostic? detail = double.IsFinite(observed) && double.IsFinite(expected)
                        ? new(family, observed, expected) : null;
                    throw end.Refuse(GordonNetworkFailure.BoundaryCurvature, i, boundaryCurvature: detail);
                }
                second[i] = InBoundaryFrame(crossing.SecondDerivative.Subtract(onFace), frame);
            }
        }
        if (first.Length == 1)
            return new(ConstantField(first[0]), second is null ? null : ConstantField(second[0]));
        var degree = Math.Min(3, end.Sites.Length - 1);
        return new(FitNetworkSamples(first, end.Sites, end.AlongU, end.SectionIndex, crossTangent: true, degree),
            second is null ? null : FitNetworkSamples(second, end.Sites, end.AlongU, end.SectionIndex, crossTangent: true, degree));

        static BSplineCurve ConstantField(Point3d value) => new(1, [value, value], [0, 0, 1, 1]);
    }

    private static (Vector3d First, Vector3d Second) ReadCrossedBoundaryTarget(CrossedBoundaryEnd end, double parameter,
        BoundaryLoftFields corrections, out BoundaryNetworkFaceFrame frame)
    {
        var side = parameter < 1 ? SplineKnotSide.Right : SplineKnotSide.Left;
        var natural = ReadCrossedBoundaryNatural(end, parameter, out frame);
        var tangent = natural.Add(FromBoundaryFrame(corrections.First.Evaluate(parameter, side), frame));
        var curvature = corrections.Second is { } second
            ? ReadBoundaryCurvature(tangent, frame).Add(FromBoundaryFrame(second.Evaluate(parameter, side), frame))
            : default;
        return (tangent, curvature);
    }

    private static Vector3d ReadCrossedBoundaryNatural(CrossedBoundaryEnd end, double parameter, out BoundaryNetworkFaceFrame frame)
    {
        if (end.Neighbor is { } neighbor)
            return ReadBoundaryTangent(end.Boundary, neighbor, end.Condition, end.Gap, end.AtStart, end.AlongU, end.SectionIndex,
                parameter, out frame);
        var side = parameter < 1 ? SplineKnotSide.Right : SplineKnotSide.Left;
        var jet = end.Boundary.EvaluateJet(parameter, side);
        if (!end.Condition.Faces.TryEvaluateFrame(jet.Position, jet.FirstDerivative, out frame))
            throw end.Refuse(GordonNetworkFailure.BoundaryTangency);
        return default;
    }

    private static (Vector3d First, Vector3d Second) ReadCrossedSurfaceDerivatives(BSplineSurface surface, CrossedBoundaryEnd end,
        double parameter)
    {
        var side = parameter < 1 ? SplineKnotSide.Right : SplineKnotSide.Left;
        if (end.AlongU)
        {
            var jet = surface.EvaluateJet(parameter, end.EndSite, side, end.EndSide);
            return (jet.DerivativeV, jet.DerivativeVV);
        }
        var across = surface.EvaluateJet(end.EndSite, parameter, end.EndSide, side);
        return (across.DerivativeU, across.DerivativeUU);
    }

    private static void VerifyCrossedEnd(BSplineSurface surface, CrossedBoundaryEnd end, BoundaryLoftFields corrections,
        CancellationToken cancellationToken)
    {
        for (var i = 0; i <= 2 * BoundaryFieldFitSteps; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = i / (2d * BoundaryFieldFitSteps);
            var wanted = ReadCrossedBoundaryTarget(end, t, corrections, out var frame);
            var actual = ReadCrossedSurfaceDerivatives(surface, end, t);
            if (!HasCrossedTangent(actual.First, frame, end.AtStart) ||
                !(actual.First.Subtract(wanted.First).Length <= BoundaryFieldFitTolerance * wanted.First.Length))
                throw end.Refuse(GordonNetworkFailure.BoundaryTangency);
            if (corrections.Second is null)
                continue;
            var scale = Math.Max(wanted.Second.Length, Math.Max(wanted.First.Length * 1e-3, 1e-9));
            var onFace = ReadBoundaryCurvature(actual.First, frame);
            if (!HasCrossedCurvature(actual.First, actual.Second, actual.First, onFace, frame, end.Size, out _, out _) ||
                !(actual.Second.Subtract(wanted.Second).Length <= BoundaryFieldFitTolerance * scale))
                throw end.Refuse(GordonNetworkFailure.BoundaryCurvature);
        }
    }

    private static bool HasCrossedTangent(Vector3d direction, BoundaryNetworkFaceFrame frame, bool atStart)
    {
        var length = direction.Length;
        return length > 0 && Math.Abs(direction.Dot(frame.Normal)) <= CrossedBoundaryLean * length &&
            (atStart ? 1 : -1) * direction.Dot(frame.Outward) > CrossedBoundaryLean * length;
    }

    private static GordonBoundaryCrossingDiagnostic? DescribeCrossedTangentFailure(Vector3d direction, BoundaryNetworkFaceFrame frame,
        CrossedBoundaryEnd end)
    {
        var length = direction.Length;
        if (!double.IsFinite(length))
            return null;
        var family = end.AlongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        if (!(length > 0))
            return new(GordonBoundaryCrossingFailure.NoDirection, family, null, null);
        var lean = Math.Abs(direction.Dot(frame.Normal));
        if (!double.IsFinite(lean))
            return null;
        var threshold = CrossedBoundaryLean * length;
        if (lean > threshold)
        {
            var angle = double.RadiansToDegrees(Math.Asin(Math.Clamp(lean / length, 0, 1)));
            var continuity = end.Condition.Order == 2 ? SurfaceContinuityLevel.G2 : SurfaceContinuityLevel.G1;
            return new(GordonBoundaryCrossingFailure.LeavesFace, family, continuity, angle);
        }
        var outward = (end.AtStart ? 1 : -1) * direction.Dot(frame.Outward);
        return double.IsFinite(outward) && outward <= threshold
            ? new(GordonBoundaryCrossingFailure.TurnsBack, family, null, null)
            : null;
    }

    private static bool HasCrossedCurvature(Vector3d observedTangent, Vector3d observedCurvature, Vector3d expectedTangent, Vector3d onFace,
        BoundaryNetworkFaceFrame frame, double size, out double observed, out double expected)
    {
        var projected = expectedTangent.Subtract(frame.Normal.Scale(expectedTangent.Dot(frame.Normal)));
        expected = onFace.Dot(frame.Normal) / projected.LengthSquared;
        observed = observedCurvature.Dot(frame.Normal) / observedTangent.LengthSquared;
        return Math.Abs(observed - expected) <= CrossedBoundaryCurvatureTolerance * Math.Max(Math.Abs(expected), 1 / size);
    }

    private static Point3d InBoundaryFrame(Vector3d vector, BoundaryNetworkFaceFrame frame) =>
        new(vector.Dot(frame.Tangent), vector.Dot(frame.Outward), vector.Dot(frame.Normal));

    private static Vector3d FromBoundaryFrame(Point3d coordinates, BoundaryNetworkFaceFrame frame) =>
        frame.Tangent.Scale(coordinates.X).Add(frame.Outward.Scale(coordinates.Y)).Add(frame.Normal.Scale(coordinates.Z));
}
