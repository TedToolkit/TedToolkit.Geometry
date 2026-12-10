// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-radius contact and high-order section construction in SolidCore's blend/fillet_section.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed class CoaxialHighOrderRoundChart
{
    private const int MaximumSeedControls = 257;
    private const int MaximumSeedProofCells = 1024;
    private static readonly Lazy<double> EqualAreaWeight = new(() => ExactRoundBuilder.GetEqualAreaThumbweight(2, Math.PI / 2));
    private static readonly Lazy<IntervalTaylor?> EqualAreaWeightBound = new(() =>
        new EqualAreaRoundWeight(2).TryRead((Interval)0, 0, out var weight) ? weight : null);
    private readonly HomogeneousBSplineCurve _section;
    private readonly double _offset;
    private readonly bool _planeFirst;

    private CoaxialHighOrderRoundChart(HomogeneousBSplineCurve leader, Circle3d circle, Vector3d axis, BSplineCurve section,
        double offset, bool planeFirst)
    {
        LeaderForm = leader;
        LeaderCircle = circle;
        Axis = axis;
        _section = HomogeneousBSplineCurve.FromCartesianCurve(section);
        _offset = offset;
        _planeFirst = planeFirst;
    }

    internal HomogeneousBSplineCurve LeaderForm { get; }
    internal Circle3d LeaderCircle { get; }
    internal Vector3d Axis { get; }

    internal static CoaxialHighOrderRoundChart? Create(HighOrderRoundSurface3d definition)
    {
        if (definition.Order != 2 || definition.Thumbweight.HasValue ||
            definition.Leader is not HomogeneousBSplineCurve { Degree: 2, ControlPoints.Length: <= 17 } leader ||
            !IsClamped(leader.Knots, 2) || definition.Domain.U != new ParameterInterval(leader.DomainStart, leader.DomainEnd) ||
            !leader.TryToBSplineCurve(out var guide))
            return null;

        var planeFirst = definition.First.Surface is PlanarSurface3d;
        var flat = planeFirst ? definition.First : definition.Second;
        var curved = planeFirst ? definition.Second : definition.First;
        var flatSeed = planeFirst ? definition.FirstSeed : definition.SecondSeed;
        var curvedSeed = planeFirst ? definition.SecondSeed : definition.FirstSeed;
        if (flat.Surface is not PlanarSurface3d plane ||
            curved.Surface is not BSplineSurface { DegreeU: 2, DegreeV: 1, ControlPointCountU: <= 25, ControlPointCountV: 2 } cylinder ||
            flatSeed is not BSplineCurve2d { Degree: 1, ControlPoints.Length: <= MaximumSeedControls } planeTrace ||
            curvedSeed is not BSplineCurve2d { Degree: 1, ControlPoints.Length: <= MaximumSeedControls } cylinderTrace ||
            !IsClamped(cylinder.KnotsU, 2) || !IsClamped(cylinder.KnotsV, 1) || cylinder.Weights.IsEmpty ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var planeNormal))
            return null;

        var offset = Math.Abs(flat.SignedOffset);
        if (!(offset > 0 && offset == Math.Abs(curved.SignedOffset)))
            return null;
        var axis = planeNormal.Scale(-Math.Sign(flat.SignedOffset));
        var scale = Math.Max(1, Math.Max(offset, plane.Origin.MaximumMagnitude));
        foreach (var point in guide.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);
        foreach (var point in cylinder.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);
        var roundoff = CertifiedGeometry.Gamma(128) * scale;
        if (!(roundoff > 0 && roundoff <= definition.Tolerance / 8))
            return null;

        try
        {
            if (!guide.TryReadOffsetCircle(roundoff, out var candidate, out _) ||
                !(candidate.Radius > 64 * roundoff && offset > 64 * roundoff) ||
                candidate.Frame.ZAxis.Cross(axis).Length * candidate.Radius > roundoff)
                return null;
            var height = candidate.Center.OffsetFrom(plane.Origin).Dot(axis);
            if (Math.Abs(height) > roundoff)
                return null;
            var center = candidate.Center.Along(axis, -height);
            var angularAxis = candidate.Frame.ZAxis.Dot(axis) > 0 ? axis : axis.Scale(-1);
            if (!Frame3d.TryCreateFromStep(center, angularAxis, candidate.Frame.XAxis, out var guideFrame) ||
                !CertifyCircularTraversal(leader, guideFrame, candidate.Radius, out _) ||
                !TryReadAxialCylinder(cylinder, guideFrame, axis, candidate.Radius, offset * Math.Sign(curved.SignedOffset),
                    roundoff, out var ring) ||
                !CertifyPositiveSeedBranch(leader, definition.Domain.U, guideFrame, cylinder, ring, cylinderTrace, plane, planeTrace))
                return null;

            // In the positive meridian the ball center is at (R+r,-r). The cap rail moves only radially
            // and the cylinder rail only axially with the radius multiplier. Both highest-order jets are zero.
            var radius = candidate.Radius;
            var weight = EqualAreaWeight.Value;
            var section = ExactRoundBuilder.CreateHighOrderSection(new(radius + offset, 0, 0), [new(offset, 0, 0), default],
                new(radius, 0, -offset), [new(0, 0, -offset), default], weight);
            return new(leader, new(guideFrame, radius), axis, planeFirst ? section : section.Reverse(), offset, planeFirst);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    internal bool TryEvaluate(double u, double v, SplineKnotSide side, int order, out SurfaceDerivatives3d jet)
    {
        jet = default;
        var outside = v < 0 || v > 1;
        if (outside && !BlendSectionContinuation.HasPositiveWeights(v, EqualAreaWeight.Value))
            return false;
        Span<Vector3d> along = stackalloc Vector3d[order];
        Span<Vector3d> across = stackalloc Vector3d[order];
        var center = LeaderCircle.Center;
        var lead = LeaderForm.EvaluateDerivatives(u, along, side);
        var local = _section.EvaluateDerivatives(v, across, SplineKnotSide.Right, extrapolate: outside);
        var radial = ReadRadial(lead.OffsetFrom(center));
        var point = center.Along(radial, local.X).Along(Axis, local.Z);
        if (!point.IsFinite)
            return false;
        jet = new(point, default, default, default, default, default);
        if (order == 0)
            return true;
        var radialU = ReadRadial(along[0]);
        var du = radialU.Scale(local.X);
        var dv = radial.Scale(across[0].X).Add(Axis.Scale(across[0].Z));
        if (!du.IsFinite || !dv.IsFinite)
            return false;
        jet = new(point, du, dv, default, default, default);
        if (order == 1)
            return true;
        var duu = ReadRadial(along[1]).Scale(local.X);
        var duv = radialU.Scale(across[0].X);
        var dvv = radial.Scale(across[1].X).Add(Axis.Scale(across[1].Z));
        if (!duu.IsFinite || !duv.IsFinite || !dvv.IsFinite)
            return false;
        jet = new(point, du, dv, duu, duv, dvv);
        return true;

        Vector3d ReadRadial(Vector3d value) => value.Subtract(Axis.Scale(value.Dot(Axis))).Divide(LeaderCircle.Radius);
    }

    internal bool TryReadSectionControls(Span<HomogeneousTaylorControl> controls)
    {
        if (controls.Length != _section.ControlPoints.Length || EqualAreaWeightBound.Value is not { } weightBound)
            return false;
        Interval radius = LeaderCircle.Radius;
        Interval offset = _offset;
        Span<HomogeneousTaylorControl> analytic = stackalloc HomogeneousTaylorControl[8];
        HighOrderSectionBasis.ReadVarying(weightBound,
            [new(radius + offset, (Interval)0, (Interval)0), new(offset, (Interval)0, (Interval)0), default],
            [new(radius, (Interval)0, (Interval)0 - offset), new((Interval)0, (Interval)0, (Interval)0 - offset), default], analytic);
        // Normalize the retained homogeneous profile as a whole; this is its actual evaluated rational basis.
        var scale = (Interval)_section.ControlPoints[0].Weight;
        var analyticScale = (_planeFirst ? analytic[0] : analytic[^1]).Weight[0];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = _section.ControlPoints[i];
            var ideal = _planeFirst ? analytic[i] : analytic[^(i + 1)];
            var weight = ((Interval)control.Weight / scale).Hull(ideal.Weight[0] / analyticScale);
            if (!(weight.Low > 0 && double.IsFinite(weight.High)))
                return false;
            var x = ((Interval)control.Numerator.X / scale).Hull(ideal.Point.X[0] / analyticScale);
            var z = ((Interval)control.Numerator.Z / scale).Hull(ideal.Point.Z[0] / analyticScale);
            controls[i] = new(new(x, (Interval)0, z), weight);
        }
        return true;
    }

    private static bool TryReadAxialCylinder(BSplineSurface cylinder, Frame3d guide, Vector3d axis, double radius,
        double signedOffset, double roundoff, out BSplineCurve ring)
    {
        ring = null!;
        var controls = cylinder.ControlPoints;
        var weights = cylinder.Weights;
        var step = controls[1].OffsetFrom(controls[0]).Dot(axis);
        var height = controls[0].OffsetFrom(guide.Origin).Dot(axis);
        var contact = -Math.Abs(signedOffset);
        if (!(Math.Min(height, height + step) + roundoff < contact && contact < Math.Max(height, height + step) - roundoff))
            return false;

        var rowCenter = guide.Origin.Along(axis, height);
        var row = new Point3d[cylinder.ControlPointCountU];
        var rowWeights = new double[row.Length];
        for (var u = 0; u < row.Length; u++)
        {
            var i = 2 * u;
            var delta = new RoundedVector3d(controls[i + 1]) - new RoundedVector3d(controls[i]);
            if (!(weights[i] > 0 && weights[i] == weights[i + 1]) ||
                (delta - new RoundedVector3d(axis) * (Interval)step).ScaledLength().High > roundoff)
                return false;
            row[u] = controls[i];
            rowWeights[u] = weights[i];
        }
        if (row[0] != row[^1] || rowWeights[0] != rowWeights[^1] ||
            !cylinder.LiesOnAnalyticSupport(new CylinderSurface3d(guide, radius)))
            return false;
        var firstRadial = row[0].OffsetFrom(rowCenter);
        ring = new(cylinder.DegreeU, row, cylinder.KnotsU, rowWeights);
        var angularSign = Math.Sign(step) * Math.Sign(signedOffset);
        if (!Frame3d.TryCreateFromStep(rowCenter, axis.Scale(angularSign), firstRadial, out var ringFrame) ||
            !CertifyCircularTraversal(ring, ringFrame, radius, out var sweep))
            return false;
        // This winding direction times the axial ruling direction gives the authored normal sign;
        // the signed offset then pushes away from the axis on the certified positive contact branch.
        return Math.Abs(sweep - Math.Tau) <= 1e-11;
    }

    private static bool CertifyCircularTraversal(ICurve3d form, Frame3d frame, double radius, out double sweep)
    {
        sweep = 0;
        if (!CertifiedCurveSegments.TryRead(form, new(form.DomainStart, form.DomainEnd), false, 0, out var spans))
            return false;
        var axis = new RoundedVector3d(frame.ZAxis);
        var center = new RoundedVector3d(frame.Origin);
        foreach (var span in spans)
        {
            if (span is not [var a, var b, var c] || !(a.Weight.Low > 0 && b.Weight.Low > 0 && c.Weight.Low > 0))
                return false;
            var x = RadialNumerator(a);
            var y = RadialNumerator(b);
            var z = RadialNumerator(c);
            var xy = axis.Dot(x.Cross(y));
            var xz = axis.Dot(x.Cross(z));
            var yz = axis.Dot(y.Cross(z));
            var mid = x / a.Weight + z / c.Weight;
            // These are the four sign coefficients of P x P' after removing positive Bernstein factors.
            if (!(xy.Low > 0 && (xy + xz).Low > 0 && (xz + yz).Low > 0 && yz.Low > 0 &&
                xz.Low > 0 && mid.Dot(x).Low > 0 && mid.Dot(y).Low > 0 && mid.Dot(z).Low > 0))
                return false;
        }
        return HomogeneousBSplineCurve.TryMeasureConicSweep(form, frame, radius, radius, out sweep);

        RoundedVector3d RadialNumerator(RoundedSplineControl control)
        {
            var offset = new RoundedVector3d(control.X, control.Y, control.Z) - center * control.Weight;
            return offset - axis * offset.Dot(axis);
        }

    }

    private static bool CertifyPositiveSeedBranch(HomogeneousBSplineCurve leader, ParameterInterval domain, Frame3d guide,
        BSplineSurface cylinder, BSplineCurve ring, BSplineCurve2d cylinderSeed, PlanarSurface3d plane, BSplineCurve2d planeSeed)
    {
        var chart = cylinder.ActiveSurfaceBounds;
        foreach (var uv in cylinderSeed.ControlPoints)
            if (!chart.Contains(uv))
                return false;

        var center = new RoundedVector3d(guide.Origin);
        var x = new RoundedVector3d(guide.XAxis);
        var y = new RoundedVector3d(guide.YAxis);
        var planeOrigin = new RoundedVector3d(plane.Origin);
        var planeU = new RoundedVector3d(plane.AxisU);
        var planeV = new RoundedVector3d(plane.AxisV);
        var pending = new Stack<ParameterInterval>();
        var cuts = leader.Knots.ToArray().Concat(cylinderSeed.Knots.ToArray()).Concat(planeSeed.Knots.ToArray())
            .Where(knot => domain.Min < knot && knot < domain.Max).Append(domain.Min).Append(domain.Max).Distinct().Order().ToArray();
        for (var i = cuts.Length - 1; i > 0; i--)
            pending.Push(new(cuts[i - 1], cuts[i]));
        var visited = 0;
        while (pending.TryPop(out var interval))
        {
            if (++visited > MaximumSeedProofCells || !CurveGapQueries.TryEncloseCurve(leader, interval, out var points) ||
                !CurveGapQueries.TryEncloseCurve(cylinderSeed, interval, out var cylinderUv) ||
                !CurveGapQueries.TryEncloseCurve(planeSeed, interval, out var planeUv))
                return false;
            var angularRange = new ParameterInterval(chart.U.Clamp(cylinderUv.X.Low), chart.U.Clamp(cylinderUv.X.High));
            // Enclose only the pulled-back seed range, including any adjoining angular spans it actually crosses.
            if (!CurveGapQueries.TryEncloseCurve(ring, angularRange, out var curved))
                return false;
            var flat = planeOrigin + planeU * planeUv.X + planeV * planeUv.Y;
            var curvedBranch = RadialDot(points, curved);
            var flatBranch = RadialDot(points, flat);
            if (curvedBranch.Low > 0 && flatBranch.Low > 0)
                continue;
            var middle = interval.Midpoint;
            if (curvedBranch.High <= 0 || flatBranch.High <= 0 || !(interval.Min < middle && middle < interval.Max))
                return false;
            pending.Push(new(middle, interval.Max));
            pending.Push(new(interval.Min, middle));
        }
        return true;

        Interval RadialDot(RoundedVector3d a, RoundedVector3d b)
        {
            var first = a - center;
            var second = b - center;
            return first.Dot(x) * second.Dot(x) + first.Dot(y) * second.Dot(y);
        }
    }

    private static bool IsClamped(ReadOnlySpan<double> knots, int degree) =>
        knots[0] == knots[degree] && knots[^1] == knots[^(degree + 1)];
}
