// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the flux, closing strips and cap bounds in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The sign certified by an enclosure of oriented volume.</summary>
public enum BrepVolumeSign
{
    /// <summary>The enclosure includes zero.</summary>
    Undecided,
    /// <summary>The entire enclosure is strictly positive.</summary>
    Positive,
    /// <summary>The entire enclosure is strictly negative.</summary>
    Negative,
}

/// <summary>A closed interval enclosing the volume of the faces and their gap closures.</summary>
/// <param name="Lower">The lower bound in cubic model units.</param>
/// <param name="Upper">The upper bound in cubic model units.</param>
/// <param name="GapAllowance">The outward bound on the magnitude of the closing strips' and caps' flux.</param>
public readonly record struct BrepVolumeEnclosure(double Lower, double Upper, double GapAllowance)
{
    /// <summary>Gets the interval width rounded upward.</summary>
    public double Width => ((Interval)Upper).TightSubtract(Lower).High;

    /// <summary>Gets the sign proved by the bounds.</summary>
    public BrepVolumeSign Sign => Lower > 0 ? BrepVolumeSign.Positive : Upper < 0 ? BrepVolumeSign.Negative : BrepVolumeSign.Undecided;
}

/// <summary>The reason a requested volume or volume moment enclosure finished refining.</summary>
public enum BrepVolumeEnclosureStop
{
    /// <summary>The certified interval is at most as wide as requested.</summary>
    Reached,
    /// <summary>The closure floor exceeds the target, and the interval is within the target width of that floor.</summary>
    GapFloor,
    /// <summary>The refinement used its available bisections.</summary>
    Budget,
    /// <summary>The selected certificate has no remaining cells that can be split.</summary>
    Exhausted,
}

/// <summary>A certified volume interval and the outcome of refining it.</summary>
/// <param name="Enclosure">The signed volume interval and its final gap allowance.</param>
/// <param name="StopReason">Why the calculation returned this interval.</param>
/// <param name="FixedGapWidth">The outward width contributed by fixed closure allowances in the selected certificate.</param>
/// <param name="GapWidthLowerBound">A lower bound on the width achievable by further subdivision of the selected certificate.</param>
/// <param name="Bisections">The total number of face or strip cells split across the projections tried.</param>
public readonly record struct BrepVolumeRefinement(BrepVolumeEnclosure Enclosure, BrepVolumeEnclosureStop StopReason,
    double FixedGapWidth, double GapWidthLowerBound, int Bisections);

public sealed partial class Brep
{
    /// <summary>Encloses the oriented volume of a closed body with supported surface and trim forms.</summary>
    /// <param name="enclosure">Outward bounds and the gap allowance on success.</param>
    /// <param name="cancellationToken">Cancels the face, loop and edge scans.</param>
    /// <returns>True when all surface flux terms and gap closures can be enclosed.</returns>
    /// <remarks>Affine planes and bilinear polynomial charts support cavities and solids joined along an edge.
    /// Full cylinders, spheres and ring tori with their constructor layouts can use the primitive certificate.
    /// Transverse caps and swept walls can enclose a mixed rational boundary in a certified projection frame,
    /// including supported continuous spline charts made up of several knot spans.
    /// Other supported rational patches use adaptive integration over the trim sweeps.
    /// The bounds account for mismatched face traces and small open corners. An enclosure can include zero.</remarks>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetVolumeEnclosure(out BrepVolumeEnclosure enclosure, CancellationToken cancellationToken = default) =>
        TryGetVolumeEnclosureCore(out enclosure, signOnly: false, cancellationToken);

    internal BrepVolumeSign GetCertifiedVolumeSign() =>
        TryGetVolumeEnclosureCore(out var volume, signOnly: true, CancellationToken.None)
            ? volume.Sign : BrepVolumeSign.Undecided;

    /// <summary>Encloses the oriented volume and refines the interval toward a requested width.</summary>
    /// <param name="maximumWidth">The positive target width in cubic model units. Positive infinity accepts any finite enclosure.</param>
    /// <param name="refinement">The certified interval, the closure bounds, and the reason refinement finished.</param>
    /// <param name="cancellationToken">Cancels the geometry scans and bisections.</param>
    /// <returns>True when a finite interval was certified. The stop reason says whether the width was reached.</returns>
    /// <remarks>The calculation refines smooth trim sweeps and paired boundary strips. Fixed corner closures can
    /// limit the attainable width. The returned interval remains valid at any refinement stop.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The target width is nonpositive or NaN.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetVolumeEnclosure(double maximumWidth, out BrepVolumeRefinement refinement,
        CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maximumWidth);
        if (double.IsNaN(maximumWidth))
            throw new ArgumentOutOfRangeException(nameof(maximumWidth));
        return TryEncloseVolumeWidth(maximumWidth, relative: false, out refinement, cancellationToken);
    }

    private bool TryEncloseVolumeWidth(double width, bool relative, out BrepVolumeRefinement refinement,
        CancellationToken cancellationToken)
    {
        refinement = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (_faces.Length == 0 || !(IsClosedManifold || IsClosedTouchingSolids))
            return false;

        BrepVolumeEnclosure? direct = null;
        var bisections = 0;
        var fallbackStop = BrepVolumeEnclosureStop.Exhausted;
        try
        {
            if (TryEncloseDirectVolume(out var quick, cancellationToken))
            {
                direct = quick;
                if (Reached(quick))
                {
                    refinement = DirectResult(quick, BrepVolumeEnclosureStop.Reached, 0);
                    return true;
                }
            }
            if (TryReadProjectionBounds(out var bounds, out var signs))
            {
                var ordinaryAxis = ReadFluxAxis(bounds);
                BrepVolumeRefinement? projected;
                if (!relative && double.IsFinite(width))
                {
                    var preferredAxis = ReadRefinedVolumeAxis(bounds);
                    projected = TryRefineAbsolute(bounds, signs, preferredAxis, promote: true, out var changedCutOrder);
                    if (projected is { } preferred && Reached(preferred.Enclosure))
                    {
                        refinement = preferred;
                        return true;
                    }
                    if ((preferredAxis != ordinaryAxis || changedCutOrder || projected is null) &&
                        TryRefineAbsolute(bounds, signs, ordinaryAxis, promote: false, out _) is { } ordinary &&
                        (projected is not { } previous || ordinary.Enclosure.Width < previous.Enclosure.Width))
                        projected = ordinary;
                    // When both rules chose the same axis, an exhausted cell budget says
                    // nothing about either transverse flux. Compare their uncut bounds
                    // and refine only the narrower one, reusing its prepared cells.
                    if (preferredAxis == ordinaryAxis && projected is { StopReason: BrepVolumeEnclosureStop.Budget } spent &&
                        TryTransverseProjection(bounds, signs, preferredAxis) is { } transverse &&
                        transverse.Enclosure.Width < spent.Enclosure.Width)
                        projected = transverse;
                }
                else
                    projected = RefineAxis(bounds, signs, ordinaryAxis, promote: false, out _);

                if (projected is { } measured)
                {
                    if (direct is not { } baseline || measured.Enclosure.Width <= baseline.Width)
                    {
                        refinement = measured with { Bisections = bisections };
                        return true;
                    }
                    if (measured.StopReason == BrepVolumeEnclosureStop.Budget)
                        fallbackStop = measured.StopReason;
                }
                else if (direct is null && TryEncloseFastProjectedVolume(bounds, signs, out var quickProjection, cancellationToken))
                    direct = quickProjection;
            }
        }
        catch (ArithmeticException)
        {
            // The direct interval stays valid if a subsequent range cannot be evaluated.
        }
        if (direct is not { } fallback)
            return false;
        refinement = DirectResult(fallback, Reached(fallback) ? BrepVolumeEnclosureStop.Reached : fallbackStop, bisections);
        return true;

        bool Reached(BrepVolumeEnclosure enclosure) => enclosure.Width <=
            (relative ? ScaleWidth(width, Math.Max(Math.Abs(enclosure.Lower), Math.Abs(enclosure.Upper))).Low : width);

        BrepVolumeRefinement? RefineAxis(Bounds3d box, int[] signs, int axis, bool promote, out bool changedCutOrder)
        {
            var work = new VolumeFluxWork(axis, width, signOnly: false, refineStrips: true, relative: relative,
                promoteRationalSweeps: promote);
            try
            {
                var success = TryEncloseProjectedBoundary(VolumeProjection.Cardinal(box.Midpoint, axis), null, signs, 0,
                    out var enclosure, out var result, cancellationToken, work);
                changedCutOrder = work.ChangedCutOrder;
                return success && result is { } measured
                    ? new(enclosure, measured.Stop, measured.FixedWidth, measured.LeastWidth, measured.Bisections) : null;
            }
            finally
            {
                bisections += work.Bisections;
            }
        }

        BrepVolumeRefinement? TryTransverseProjection(Bounds3d box, int[] signs, int spentAxis)
        {
            VolumeFluxWork? chosen = null;
            var narrowest = double.PositiveInfinity;
            for (var axis = 0; axis < 3; axis++)
            {
                if (axis == spentAxis) continue;
                var work = new VolumeFluxWork(axis, width, signOnly: false, refineStrips: true,
                    promoteRationalSweeps: true, deferCuts: true);
                try
                {
                    if (TryEncloseProjectedBoundary(VolumeProjection.Cardinal(box.Midpoint, axis), null, signs, 0,
                            out var initial, out _, cancellationToken, work) && initial.Width < narrowest)
                    {
                        narrowest = initial.Width;
                        chosen = work;
                    }
                }
                catch (ArithmeticException)
                {
                    // A projection with unsupported interval arithmetic cannot supply an alternative.
                }
            }
            if (chosen is null) return null;
            try
            {
                if (chosen.RefinePending(cancellationToken) is not { } refined) return null;
                // A cardinal projection's determinant is exactly one.
                var enclosure = new BrepVolumeEnclosure(refined.Bounds.Low, refined.Bounds.High, refined.Allowance);
                return new(enclosure, refined.Stop, refined.FixedWidth, refined.LeastWidth, chosen.Bisections);
            }
            catch (ArithmeticException)
            {
                return null;
            }
            finally
            {
                bisections += chosen.Bisections;
            }
        }

        BrepVolumeRefinement? TryRefineAbsolute(Bounds3d box, int[] signs, int axis, bool promote, out bool changedCutOrder)
        {
            try
            {
                return RefineAxis(box, signs, axis, promote, out changedCutOrder);
            }
            catch (ArithmeticException)
            {
                changedCutOrder = false;
                return null;
            }
        }

        static BrepVolumeRefinement DirectResult(BrepVolumeEnclosure enclosure, BrepVolumeEnclosureStop stop, int bisections) =>
            new(enclosure, stop, ((Interval)enclosure.GapAllowance).TightMultiply(2).High, 0, bisections);
    }

    private static int ReadRefinedVolumeAxis(Bounds3d bounds)
    {
        var size = bounds.Size;
        // The native volume enclosure uses Z unless a transverse direction is
        // more than twice as short. The equal-ratio case still uses Z.
        return size.IsFinite && Math.Min(size.X, size.Y) < .5 * size.Z ? (size.X <= size.Y ? 0 : 1) : 2;
    }

    private static Interval ScaleWidth(double fraction, double magnitude)
    {
        if (double.IsPositiveInfinity(fraction))
            return new(double.PositiveInfinity, double.PositiveInfinity);
        if (double.IsPositiveInfinity(fraction * magnitude))
            return new(double.MaxValue, double.PositiveInfinity);
        var scaled = ((Interval)fraction).TightMultiply(magnitude);
        return new(Math.Max(0, scaled.Low), scaled.High);
    }

    private bool TryGetVolumeEnclosureCore(out BrepVolumeEnclosure enclosure, bool signOnly, CancellationToken cancellationToken)
    {
        enclosure = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (_faces.Length == 0 || !(IsClosedManifold || IsClosedTouchingSolids))
            return false;

        try
        {
            return TryEncloseDirectVolume(out enclosure, cancellationToken) ||
                TryEncloseProjectedVolume(out enclosure, signOnly, cancellationToken);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool TryEncloseDirectVolume(out BrepVolumeEnclosure enclosure, CancellationToken cancellationToken) =>
        TryEnclosePolynomialVolume(out enclosure, cancellationToken) ||
        IdentifyCurvedPrimitive() is { } template && TryCertifyOutwardPrimitive(template, out enclosure, cancellationToken) ||
        TryEncloseAxialTensorVolume(out enclosure, cancellationToken);

    private bool TryReadVolumeSenses(out int[] signs)
    {
        signs = new int[_faces.Length];
        var voidSigns = new int[_faces.Length];
        var sideCount = new (int Material, int Void)[_faces.Length];
        foreach (var shell in _shells)
        {
            var material = !_regions[shell.Region.Index].IsVoid;
            foreach (var side in shell.Faces)
            {
                if (material)
                {
                    sideCount[side.Face.Index].Material++;
                    signs[side.Face.Index] = side.IsReversed ? 1 : -1;
                }
                else
                {
                    sideCount[side.Face.Index].Void++;
                    voidSigns[side.Face.Index] = side.IsReversed ? 1 : -1;
                }
            }
        }
        for (var i = 0; i < signs.Length; i++)
            if (sideCount[i] != (1, 1) || signs[i] == voidSigns[i])
                return false;
        return true;
    }

    private bool TryEnclosePolynomialVolume(out BrepVolumeEnclosure enclosure, CancellationToken cancellationToken)
    {
        enclosure = default;
        if (!TryReadVolumeSenses(out var signs))
            return false;
        var positions = Bounds3d.Empty;
        foreach (var vertex in _vertices)
            positions = positions.Include(vertex.Point);
        var origin = positions.IsInitial ? default : positions.Midpoint;
        var forward = new List<VolumeTrace>?[_edges.Length];
        var backward = new List<VolumeTrace>?[_edges.Length];
        Interval flux = default;
        Interval openLength = default;
        Interval stripAllowance = default;
        var capHeight = 0d;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (!VolumePatch.TryRead(face, origin, out var patch))
                return false;
            var hasLoop = false;
            foreach (var id in face.Loops)
            {
                var loop = GetLoop(id);
                if (loop.Vertex.HasValue)
                    continue;
                if (loop.TrimCount == 0)
                    return false;
                hasLoop = true;
                VolumeUv first = default;
                VolumeUv previous = default;
                Interval loopFlux = default;
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(j);
                    if (trim.Edge is not { } edge || !patch.TryReadTrim(trim.ParameterCurve, out var start, out var end))
                        return false;
                    var alongEdge = (signs[i] > 0) != trim.IsReversed;
                    ((alongEdge ? forward : backward)[edge.Index] ??= []).Add(patch.Trace(start, end));
                    if (trim.IsReversed)
                        (start, end) = (end, start);
                    if (j == 0)
                        first = start;
                    else
                        CloseCorner(previous, start, patch, ref loopFlux);
                    loopFlux = loopFlux.TightAdd(patch.Flux(start, end));
                    previous = end;
                }
                CloseCorner(previous, first, patch, ref loopFlux);
                flux = flux.TightAdd(loopFlux.TightMultiply(signs[i]));
            }
            if (!hasLoop)
                return false;
        }

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (forward[i] is not { Count: > 0 } first || backward[i] is not { } second || first.Count != second.Count)
                return false;
            for (var j = 0; j < first.Count; j++)
            {
                var a = first[j];
                var b = second[j];
                var gap = new VolumeTrace(Difference(a.Start, b.Start), Difference(a.Middle, b.Middle), Difference(a.End, b.End));
                var height = Math.Max(a.Height, b.Height);
                var area = ((Interval)gap.MaximumMagnitude).TightMultiply(((Interval)a.Speed).TightAdd(gap.Speed));
                stripAllowance = stripAllowance.TightAdd(area.TightMultiply(height));
                openLength = openLength.TightAdd(gap.Start.Length().High).TightAdd(gap.End.Length().High);
                capHeight = Math.Max(capHeight, height);
            }
        }

        var length = (Interval)openLength.High;
        var cap = ((Interval)capHeight).TightAdd(length).TightMultiply(length).TightMultiply(length).TightDivide(4);
        var allowance = stripAllowance.TightAdd(cap);
        var total = flux.TightAdd(new(-allowance.High, allowance.High));
        if (!total.IsFinite || !allowance.IsFinite)
            return false;
        enclosure = new(total.Low, total.High, allowance.High);
        return true;

        void CloseCorner(VolumeUv from, VolumeUv to, VolumePatch patch, ref Interval sum)
        {
            if (from.IsPoint && from == to)
                return;
            sum = sum.TightAdd(patch.Flux(from, to));
            var trace = patch.Trace(from, to);
            openLength = openLength.TightAdd(trace.Speed);
            capHeight = Math.Max(capHeight, trace.Height);
        }
    }

    private static RoundedVector3d Difference(RoundedVector3d a, RoundedVector3d b) =>
        new(a.X.TightSubtract(b.X), a.Y.TightSubtract(b.Y), a.Z.TightSubtract(b.Z));

    private readonly record struct VolumeUv(Interval U, Interval V)
    {
        internal bool IsPoint => U.Low == U.High && V.Low == V.High;

        internal VolumeUv Interpolate(VolumeUv end, double fraction) =>
            new(Interval.InterpolateConvex(U, end.U, fraction), Interval.InterpolateConvex(V, end.V, fraction));
    }

    private readonly record struct VolumeTrace(RoundedVector3d Start, RoundedVector3d Middle, RoundedVector3d End)
    {
        internal double Height => Math.Max(Start.Z.Magnitude, Math.Max(Middle.Z.Magnitude, End.Z.Magnitude));
        internal double MaximumMagnitude => Math.Max(Start.Length().High, Math.Max(Middle.Length().High, End.Length().High));
        internal double Speed => ((Interval)Math.Max(Difference(Middle, Start).Length().High,
            Difference(End, Middle).Length().High)).TightMultiply(2).High;
    }

    private readonly record struct VolumePatch(RoundedVector3d A, RoundedVector3d B, RoundedVector3d C, RoundedVector3d D,
        Bounds2d Domain, bool UnboundedPlane)
    {
        internal static bool TryRead(BrepFace face, Point3d origin, out VolumePatch patch)
        {
            patch = default;
            var offset = new RoundedVector3d(origin);
            if (face.Plane is { } plane)
            {
                // An authored plane's coordinates apply outside its modeled rectangle as well.
                patch = new(Difference(new(plane.Origin), offset), new(plane.AxisU), new(plane.AxisV), default, default, true);
                return true;
            }
            var form = face.NurbsForm;
            if (form is not { DegreeU: 1, DegreeV: 1 } || form.ControlPoints.Length != 4)
                return false;
            var weights = form.Weights;
            if (!weights.IsEmpty)
            {
                var first = weights[0];
                foreach (var weight in weights)
                    if (!(weight == first && weight > 0))
                        return false;
            }

            var controls = form.ControlPoints;
            var p00 = new RoundedVector3d(controls[0]);
            var p01 = new RoundedVector3d(controls[1]);
            var p10 = new RoundedVector3d(controls[2]);
            var p11 = new RoundedVector3d(controls[3]);
            var b = Difference(p10, p00);
            var c = Difference(p01, p00);
            var d = Difference(Difference(p11, p01), b);
            patch = new(Difference(p00, offset), b, c, d, form.ActiveSurfaceBounds, false);
            return true;
        }

        internal bool TryReadTrim(ICurve3d? curve, out VolumeUv start, out VolumeUv end)
        {
            start = default;
            end = default;
            if (curve is null || !(curve.DomainStart < curve.DomainEnd) ||
                !CertifiedCurveSegments.TryRead(curve, new(curve.DomainStart, curve.DomainEnd), reversed: false, 0, out var nets) ||
                nets.Count != 1 || nets[0] is not [var first, var last] ||
                first.Weight != last.Weight || first.Weight.Low != first.Weight.High || !(first.Weight.Low > 0))
                return false;

            start = Normalize(first);
            end = Normalize(last);
            return start.U.IsFinite && start.V.IsFinite && end.U.IsFinite && end.V.IsFinite;
        }

        private VolumeUv Normalize(RoundedSplineControl point)
        {
            var u = point.X.TightDivide(point.Weight);
            var v = point.Y.TightDivide(point.Weight);
            return UnboundedPlane ? new(u, v) : new(NormalizeAxis(u, Domain.U), NormalizeAxis(v, Domain.V));
        }

        private static Interval NormalizeAxis(Interval parameter, ParameterInterval axis)
        {
            if (parameter == (Interval)axis.Min)
                return 0;
            if (parameter == (Interval)axis.Max)
                return 1;
            if (parameter.Low < axis.Min || parameter.High > axis.Max)
                return new(double.NegativeInfinity, double.PositiveInfinity);
            return parameter.TightSubtract(axis.Min).TightDivide(((Interval)axis.Max).TightSubtract(axis.Min));
        }

        internal VolumeTrace Trace(VolumeUv start, VolumeUv end)
        {
            var deltaU = end.U.TightSubtract(start.U);
            var deltaV = end.V.TightSubtract(start.V);
            var first = Position(start);
            var derivative = B * deltaU + C * deltaV + D * (start.U.TightMultiply(deltaV).TightAdd(start.V.TightMultiply(deltaU)));
            return new(first, first + derivative * .5, Position(end));
        }

        private RoundedVector3d Position(VolumeUv uv) => A + B * uv.U + C * uv.V + D * uv.U.TightMultiply(uv.V);

        internal Interval Flux(VolumeUv start, VolumeUv end)
        {
            var delta = start.U.TightSubtract(end.U);
            if (delta == default)
                return default;
            // Green's theorem reduces the face flux to -G du. G on an affine trim is
            // polynomial of degree at most four, so this five-point closed rule is exact.
            var n0 = B.Cross(C).Z;
            var nu = B.Cross(D).Z;
            var nv = D.Cross(C).Z;
            ReadOnlySpan<int> weights = [7, 32, 12, 32, 7];
            Interval sum = default;
            for (var i = 0; i < weights.Length; i++)
            {
                var (u, v) = start.Interpolate(end, .25 * i);
                var zBase = A.Z.TightAdd(B.Z.TightMultiply(u));
                var zSlope = C.Z.TightAdd(D.Z.TightMultiply(u));
                var nBase = n0.TightAdd(nu.TightMultiply(u));
                var linear = zBase.TightMultiply(nv).TightAdd(zSlope.TightMultiply(nBase));
                var quadratic = zSlope.TightMultiply(nv);
                var integral = zBase.TightMultiply(nBase)
                    .TightAdd(v.TightMultiply(linear.TightDivide(2).TightAdd(v.TightMultiply(quadratic.TightDivide(3)))))
                    .TightMultiply(v);
                sum = sum.TightAdd(integral.TightMultiply(weights[i]));
            }
            return sum.TightMultiply(delta).TightDivide(90);
        }
    }
}
